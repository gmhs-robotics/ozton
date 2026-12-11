mod dashboard;
mod log;
mod layout;
mod models;
mod scene;
use macroquad::prelude::*;
use std::{collections::BTreeMap,path::PathBuf};

thread_local! {static UI_FONT: std::cell::RefCell<Option<Font>>=const {std::cell::RefCell::new(None)};}
pub fn label(s:&str,x:f32,y:f32,size:f32,c:Color) {
    UI_FONT.with(|slot| {
        let font=slot.borrow();
        draw_text_ex(s,x,y,TextParams{font:font.as_ref(),font_size:size.round().max(1.0) as u16,color:c,..Default::default()});
    });
}
pub fn label_width(s:&str,size:u16)->f32{
    UI_FONT.with(|slot|measure_text(s,slot.borrow().as_ref(),size,1.0).width)
}
fn configure_font(){
    // Only load locally supplied assets. No network requests or bundled font bytes.
    fn har_font(path:&std::path::Path)->Result<Vec<u8>,String>{
        use base64::Engine;
        let file=std::fs::File::open(path).map_err(|e|e.to_string())?;
        let capture:serde_json::Value=serde_json::from_reader(file).map_err(|e|e.to_string())?;
        let entries=capture["log"]["entries"].as_array().ok_or("Invalid HAR entries")?;
        let content=entries.iter().find(|entry|entry["request"]["url"].as_str()
            .is_some_and(|url|url.split('?').next().is_some_and(|u|u.ends_with("/fonts/OverridePixel.otf"))))
            .map(|entry|&entry["response"]["content"]).ok_or("OverridePixel.otf not present in HAR")?;
        if content["encoding"].as_str()!=Some("base64"){return Err("Font response has no base64 payload".into());}
        base64::engine::general_purpose::STANDARD.decode(content["text"].as_str().ok_or("Missing font body")?).map_err(|e|e.to_string())
    }
    let bytes=if let Some(path)=std::env::var_os("OZTON_REPLAY_FONT"){
        std::fs::read(path).map_err(|e|e.to_string())
    }else if let Some(path)=std::env::var_os("OZTON_REPLAY_HAR"){
        har_font(std::path::Path::new(&path))
    }else{return;};
    match bytes.and_then(|b|load_ttf_font_from_bytes(&b).map_err(|e|format!("{e:?}"))){
        Ok(font)=>UI_FONT.with(|slot|*slot.borrow_mut()=Some(font)),
        Err(error)=>eprintln!("Could not load custom font: {error}; using default font"),
    }
}
fn trim(s:&str,n:usize)->String {s.chars().take(n).collect()}
fn inside(x:f32,y:f32,w:f32,h:f32)->bool {
    let (mx,my)=mouse_position(); mx>=x&&mx<=x+w&&my>=y&&my<=y+h
}
fn button(s:&str,x:f32,y:f32,w:f32,active:bool)->bool {
    draw_rectangle(x,y,w,24.0,if active {Color::new(0.12,0.32,0.47,1.0)} else {Color::new(0.16,0.18,0.23,1.0)});
    let mut caption=s.to_owned();
    while !caption.is_empty()&&label_width(&caption,16)>w-10.0{caption.pop();}
    label(&caption,x+5.0,y+17.0,16.0,WHITE);
    inside(x,y,w,24.0)&&is_mouse_button_pressed(MouseButton::Left)
}
fn plot(name:&str,data:&[[f64;2]],t:f64,duration:f64,x:f32,y:f32,w:f32,h:f32,color:Color) {
    draw_rectangle(x,y,w,h,Color::new(0.075,0.085,0.11,1.0));
    label(&trim(name,55),x+4.0,y+16.0,15.0,color);
    if data.is_empty(){return;}
    let profiling=name.starts_with("PROFILE") && name.ends_with("_us") && !name.ends_with("total_us");
    let lo=if profiling {0.0} else {data.iter().map(|p|p[1]).fold(f64::INFINITY,f64::min)};
    let hi=if profiling {data.iter().map(|p|p[1]).fold(10000.0,f64::max)} else {data.iter().map(|p|p[1]).fold(f64::NEG_INFINITY,f64::max)};
    let span=(hi-lo).max(1e-9);
    let sx=|v:f64| x+6.0+(v/duration.max(0.001)) as f32*(w-12.0);
    let sy=|v:f64| y+h-15.0-((v-lo)/span) as f32*(h-37.0).max(1.0);
    for i in 0..=4 {let yy=y+22.0+(h-37.0)*i as f32/4.0; draw_line(x+6.0,yy,x+w-6.0,yy,1.0,DARKGRAY);}
    if profiling {draw_line(x+6.0,sy(10000.0),x+w-6.0,sy(10000.0),1.0,RED);}
    // Keep peaks even when samples outnumber horizontal pixels.
    let mut bins:BTreeMap<i32,(f64,f64)>=BTreeMap::new();
    for p in data {
        let px=sx(p[0]) as i32;
        bins.entry(px).and_modify(|v|{v.0=v.0.min(p[1]);v.1=v.1.max(p[1]);}).or_insert((p[1],p[1]));
    }
    let mut prior:Option<(i32,f64)>=None;
    for (px,(min,max)) in bins {
        draw_line(px as f32,sy(min),px as f32,sy(max),1.0,color);
        if let Some((a,v))=prior {if px-a<=4 {draw_line(a as f32,sy(v),px as f32,sy((min+max)/2.0),1.0,color);}}
        prior=Some((px,(min+max)/2.0));
    }
    let cursor=sx(t); draw_line(cursor,y+20.0,cursor,y+h-13.0,1.0,WHITE);
    let n=data.partition_point(|p|p[0]<=t);
    let value=n.checked_sub(1).and_then(|i|data.get(i)).map_or("—".into(),|p|format!("{:.4} @ {:.3}s",p[1],p[0]));
    label(&format!("{lo:.3} .. {hi:.3} | {value}"),x+5.0,y+h-3.0,13.0,LIGHTGRAY);
}
fn is_event(r:&log::Row)->bool {
    (r.kind=="EVENT" && matches!(r.text("source"),"competition"|"autonomous"|"startup"|"IMU")) || matches!(r.kind.as_str(),"SD_GAP"|"LOCALIZATION_REGISTER") ||
    (r.kind=="DSR" && r.text("status")=="applied") ||
    (matches!(r.kind.as_str(),"MOTION_STEP"|"PATH_TICK") && r.text("complete")=="true")
}
fn conf()->Conf {Conf{window_title:"Ozton Log Replay".into(),window_width:1500,window_height:900,high_dpi:true,..Default::default()}}
#[macroquad::main(conf)]
async fn main() {
    configure_font();
    let mut args=std::env::args_os().skip(1);
    let Some(path)=args.next().map(PathBuf::from) else {eprintln!("Usage: ozton-log-replay <run.log> [scene.json]");return;};
    let cfg=if let Some(file)=args.next() {
        match std::fs::read_to_string(file).map_err(|e|e.to_string()).and_then(|s|serde_json::from_str::<scene::Config>(&s).map_err(|e|e.to_string())) {
            Ok(c)=>c,Err(e)=>{eprintln!("Invalid scene: {e}");return;}
        }
    } else {scene::Config::default()};
    if ![cfg.width_m,cfg.length_m,cfg.robot_width_m,cfg.robot_length_m,cfg.robot_height_m].iter().all(|v|v.is_finite()&&*v>0.0) {
        eprintln!("Scene dimensions must be positive and finite");return;
    }
    let sessions=match log::read(&path) {Ok(s) if !s.is_empty()=>s,Ok(_)=>{eprintln!("No records");return;},Err(e)=>{eprintln!("{e}");return;}};
    let scene_configs:Vec<_>=sessions.iter().map(|s|cfg.for_session(s)).collect();
    let asset_dir=cfg.asset_dir.as_deref().map(PathBuf::from).or_else(||{
        [PathBuf::from("models"),PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("models")]
            .into_iter().find(|path|path.join("field.glb").is_file())
    });
    let assets=asset_dir.as_deref().and_then(|dir|match models::Assets::load(dir,cfg.width_m,cfg.length_m,cfg.override_goals,cfg.initial_objects){
        Ok(value)=>Some(value),
        Err(error)=>{eprintln!("Detailed assets unavailable; using primitive scene: {error}");None}
    });
    let mut use_models=assets.is_some();
    let initial_layout=if cfg.initial_objects {scene::FieldLayout::Match}else{scene::FieldLayout::Empty};
    let mut field_layout=initial_layout;
    let mut selected=0usize; let mut t=0.0f64; let mut play=false; let mut speed=1.0f64;
    let mut top=false; let mut follow=false; let mut future=false; let mut ranges=true;
    let mut layers=[true,true,true,false,false];
    let mut pan=Vec3::ZERO; let mut az=0.7f32; let mut pitch=0.95f32; let mut distance=5.5f32;
    let mut scroll=0usize; let mut query=String::new(); let mut searching=false; let mut tab=0usize; let mut graph_focus=false;
    let mut pinned=dashboard::preset(&sessions[0],0); let mut mouse=mouse_position();
    let events:Vec<Vec<(f64,String)>>=sessions.iter().map(|s| s.rows.iter()
        .filter(|r|is_event(r)).filter_map(|r|Some((r.time?,dashboard::event_title(r)))).collect()).collect();
    let log_rows:Vec<Vec<usize>>=sessions.iter().map(|s|s.rows.iter().enumerate().filter_map(|(i,r)|dashboard::event(r).then_some(i)).collect()).collect();
    loop {
        let s=&sessions[selected]; let cfg=&scene_configs[selected]; let w=screen_width(); let h=screen_height();
        let side=(w*0.32).clamp(220.0,520.0).min(w*0.48); let left=w-side;
        let view_h=(h*(if graph_focus {0.33}else{0.55})).max(150.0); let timeline_y=view_h+6.0;
        if !searching && is_key_pressed(KeyCode::G){graph_focus=!graph_focus;}
        if !searching && is_key_pressed(KeyCode::Space){play=!play;}
        if !searching && is_key_pressed(KeyCode::Right){t=(t+0.02).min(s.duration);play=false;}
        if !searching && is_key_pressed(KeyCode::Left){t=(t-0.02).max(0.0);play=false;}
        if !searching && is_key_pressed(KeyCode::Home){t=0.0;play=false;}
        if !searching && is_key_pressed(KeyCode::End){t=s.duration;play=false;}
        if !searching && is_key_pressed(KeyCode::T){top=!top;}
        if !searching && is_key_pressed(KeyCode::M)&&assets.is_some(){use_models=!use_models;}
        if !searching && is_key_pressed(KeyCode::F){follow=!follow;pan=Vec3::ZERO;}
        if !searching && is_key_pressed(KeyCode::L){field_layout=field_layout.next();}
        if !searching && is_key_pressed(KeyCode::R){az=0.7;pitch=0.95;distance=5.5;follow=false;top=false;pan=Vec3::ZERO;}
        if !searching && is_key_pressed(KeyCode::J) {if let Some(reg)=s.latest("LOCALIZATION_REGISTER",s.duration){t=reg.time.unwrap_or(t);play=false;}}
        if play {t=(t+get_frame_time() as f64*speed).min(s.duration); if t>=s.duration{play=false;}}
        let (mx,my)=mouse_position();
        if mx<left && my<view_h && my>65.0 {
            let dx=mx-mouse.0; let dy=my-mouse.1;
            let shift=is_key_down(KeyCode::LeftShift)||is_key_down(KeyCode::RightShift);
            if is_mouse_button_down(MouseButton::Middle)||(shift&&is_mouse_button_down(MouseButton::Right)) {
                let camera_right=if top {Vec3::X}else{vec3(az.cos(),0.0,-az.sin())};
                let camera_up=if top {vec3(0.0,0.0,-1.0)}else{vec3(-pitch.sin()*az.sin(),pitch.cos(),-pitch.sin()*az.cos())};
                let metres_per_pixel=if top{distance/view_h}else{2.0*distance*(22.5_f32.to_radians()).tan()/view_h};
                pan+=(-camera_right*dx+camera_up*dy)*metres_per_pixel;
            } else if is_mouse_button_down(MouseButton::Right) {
                if !top {az-=dx*0.008;pitch=(pitch+dy*0.008).clamp(0.12,1.54);}
            }
            let wheel=mouse_wheel().1;
            if wheel!=0.0 {
                let before=distance;
                distance=(distance*(-wheel*0.12).exp()).clamp(1.2,25.0);
                let right=if top {Vec3::X}else{vec3(az.cos(),0.0,-az.sin())};
                let up=if top {vec3(0.0,0.0,-1.0)}else{vec3(-pitch.sin()*az.sin(),pitch.cos(),-pitch.sin()*az.cos())};
                let delta=(before-distance)*if top{1.0}else{2.0*(22.5_f32.to_radians()).tan()}/view_h;
                // Preserve the pointer's location on the camera-target plane.
                pan+=(right*(mx-left/2.0)+up*(view_h/2.0-my))*delta;
            }
        }
        mouse=(mx,my);
        clear_background(Color::new(0.045,0.055,0.075,1.0));
        let target=if follow {scene::estimate_at(s,t).map_or(Vec3::ZERO,|p|scene::ground(p.x,p.y,0.0))} else {Vec3::ZERO};
        let target=target+pan;
        let position=if top {target+vec3(0.0,distance,0.0)} else {target+vec3(distance*pitch.cos()*az.sin(),distance*pitch.sin(),distance*pitch.cos()*az.cos())};
        set_camera(&Camera3D{position,target,up:if top {vec3(0.0,0.0,-1.0)} else {Vec3::Y},
            projection:if top {Projection::Orthographics} else {Projection::Perspective},
            fovy:if top {distance} else {45.0_f32.to_radians()},aspect:Some(left/view_h),viewport:Some((0,(h-view_h) as i32,left as i32,view_h as i32)),..Default::default()});
        scene::draw(s,cfg,t,&layers,future,ranges,if use_models{assets.as_ref()}else{None},field_layout);
        set_default_camera();
        if s.latest("LOCALIZATION_REGISTER",t).is_none(){
            label("UNREGISTERED / local pose is not a field position",14.0,87.0,18.0,ORANGE);
        }
        if field_layout!=scene::FieldLayout::Empty && use_models {label("Nominal starting pieces (not tracked)",14.0,131.0,15.0,GOLD);}
        if button(&format!("Field: {} (L)",field_layout.label()),(left-180.0).max(8.0),72.0,170.0,false){field_layout=field_layout.next();}
        if ranges {
            if cfg.sensors.is_empty(){label("Ranges: sensor mount geometry unavailable",14.0,109.0,16.0,LIGHTGRAY);}
            else {for (i,(index,name)) in [("0","X / right"),("1","Y / left"),("2","Z / front"),("3","W / rear")].iter().enumerate(){
                label(name,14.0+i as f32*100.0,109.0,16.0,scene::range_color(index));
            }}
        }
        draw_rectangle(0.0,0.0,left,66.0,Color::new(0.07,0.08,0.12,1.0));
        label(if use_models {"OZTON / LOG REPLAY / CAD"}else{"OZTON / LOG REPLAY / SCHEMATIC"},12.0,20.0,20.0,WHITE);
        label(&format!("{} | session {}/{} | {} rows | {} invalid/truncated",path.display(),selected+1,sessions.len(),s.rows.len(),s.skipped),12.0,36.0,15.0,LIGHTGRAY);
        if button("Top",12.0,39.0,48.0,top){top=!top;}
        if button("Follow",64.0,39.0,65.0,follow){follow=!follow;pan=Vec3::ZERO;}
        if button("Future",133.0,39.0,65.0,future){future=!future;}
        if button("Ranges",202.0,39.0,70.0,ranges){ranges=!ranges;}
        for (i,name) in scene::NAMES.iter().enumerate() {
            let x=278.0+i as f32*87.0;
            if x+84.0<left && button(name,x,39.0,84.0,layers[i]) {layers[i]=!layers[i];}
            if x+84.0<left && layers[i] {draw_rectangle(x,61.0,84.0,2.0,scene::path_color(i));}
        }
        draw_rectangle(0.0,timeline_y,left,69.0,Color::new(0.075,0.085,0.12,1.0));
        if button(if play {"Pause"} else {"Play"},10.0,timeline_y+4.0,65.0,play){if t>=s.duration {t=0.0;}play=!play;}
        if button("Reset",80.0,timeline_y+4.0,60.0,false){t=0.0;play=false;}
        if button(&format!("{speed}x"),145.0,timeline_y+4.0,65.0,false){speed=match speed{0.25=>0.5,0.5=>1.0,1.0=>2.0,2.0=>4.0,_=>0.25};}
        let change_session=button("Next session",215.0,timeline_y+4.0,104.0,false);
        label(&format!("{t:.3} / {:.3} s",s.duration),330.0,timeline_y+21.0,17.0,WHITE);
        if left>650.0 && button("Register (J)",495.0,timeline_y+4.0,105.0,false){if let Some(reg)=s.latest("LOCALIZATION_REGISTER",s.duration){t=reg.time.unwrap_or(t);play=false;}}
        let tx=12.0;let tw=(left-24.0).max(1.0);let ty=timeline_y+38.0;
        draw_rectangle(tx,ty,tw,12.0,DARKGRAY);
        let markers=&events[selected];
        for (rt,kind) in markers {
            let px=tx+(*rt/s.duration.max(0.001)) as f32*tw;
            draw_rectangle(px,ty,2.0,12.0,if kind.starts_with("SD_GAP"){RED}else{GOLD});
        }
        if !searching && is_key_pressed(KeyCode::PageUp) {
            if let Some((rt,_))=markers.iter().rev().find(|(rt,_)|*rt<t-0.001){t=*rt;play=false;}
        }
        if !searching && is_key_pressed(KeyCode::PageDown) {
            if let Some((rt,_))=markers.iter().find(|(rt,_)|*rt>t+0.001){t=*rt;play=false;}
        }
        if inside(tx,ty-5.0,tw,24.0) {
            if let Some((rt,kind))=markers.iter().min_by(|(a,_),(b,_)| {
                let delta=|v:f64|(tx+(v/s.duration.max(0.001)) as f32*tw-mx).abs();
                delta(*a).total_cmp(&delta(*b))
            }).filter(|(rt,_)|(tx+(*rt/s.duration.max(0.001)) as f32*tw-mx).abs()<6.0) {
                label(&trim(&format!("{kind} | {rt:.3}s"),42),(mx-80.0).clamp(8.0,(left-220.0).max(8.0)),ty-8.0,14.0,GOLD);
            }
        }
        draw_rectangle(tx+(t/s.duration.max(0.001)) as f32*tw-2.0,ty-4.0,4.0,20.0,WHITE);
        if inside(tx,ty-5.0,tw,24.0)&&is_mouse_button_down(MouseButton::Left){t=((mx-tx)/tw).clamp(0.0,1.0) as f64*s.duration;play=false;}
        // Up to four user-selected channels share the replay time axis.
        let preset_y=timeline_y+70.0;
        let preset_names=["Pose","Velocity","Battery","Timing"];
        for (i,name) in preset_names.iter().enumerate(){if button(name,8.0+i as f32*75.0,preset_y,70.0,false){pinned=dashboard::preset(s,i);}}
        if button("Graphs (G)",310.0,preset_y,96.0,graph_focus){graph_focus=!graph_focus;}
        let py=preset_y+30.0;
        if pinned.is_empty(){label("Select telemetry channels on the right to plot them.",12.0,py+22.0,18.0,LIGHTGRAY);}
        let ph=((h-py)/pinned.len().max(1) as f32).max(0.0);
        for (i,name) in pinned.iter().enumerate() {
            if ph>=42.0 {if let Some(data)=s.series.get(name){
                plot(name,data,t,s.duration,8.0,py+i as f32*ph,left-16.0,ph-4.0,scene::path_color(i));
                if inside(8.0,py+i as f32*ph,left-16.0,ph-4.0)&&is_mouse_button_pressed(MouseButton::Left) {
                    t=((mx-14.0)/(left-28.0)).clamp(0.0,1.0) as f64*s.duration;play=false;
                }
            }}
        }
        draw_rectangle(left,0.0,side,h,Color::new(0.09,0.105,0.135,1.0));
        let sx=left+10.0;
        let tab_width=(side-24.0)/4.0;
        for (i,name) in ["Brain","Graphs","Logs","Records"].iter().enumerate(){
            if button(name,sx+i as f32*tab_width,8.0,tab_width-3.0,tab==i){tab=i;scroll=0;}
        }
        if button(&trim(&format!("Search: {query}"),38),sx,40.0,side-20.0,searching){searching=!searching;}
        if searching {
            while let Some(ch)=get_char_pressed(){if !ch.is_control(){query.push(ch);scroll=0;}}
            if is_key_pressed(KeyCode::Backspace){query.pop();scroll=0;}
            if is_key_pressed(KeyCode::Enter)||is_key_pressed(KeyCode::Escape){searching=false;}
        }
        if mx>=left&&my>70.0 {
            let delta=mouse_wheel().1;
            if delta>0.0{scroll=scroll.saturating_sub((delta*3.0).ceil() as usize);}
            if delta<0.0{scroll=scroll.saturating_add((-delta*3.0).ceil() as usize);}
        }
        let filter=query.to_lowercase();
        let capacity=((h-90.0)/23.0).max(1.0) as usize;
        if tab==0 {
            scroll=dashboard::brain(s,t,sx,83.0,side-20.0,h-90.0,scroll);
        } else if tab==1 {
            let channels:Vec<_>=s.series.keys().filter(|k|k.to_lowercase().contains(&filter)).collect();
            scroll=scroll.min(channels.len().saturating_sub(capacity));
            label(&format!("{} numeric channels | click to pin (4)",channels.len()),sx,83.0,15.0,LIGHTGRAY);
            for (i,name) in channels.iter().skip(scroll).take(capacity).enumerate() {
                let active=pinned.contains(*name);
                if button(&trim(name,((side-24.0)/7.5) as usize),sx,90.0+i as f32*23.0,side-20.0,active){
                    if active {pinned.retain(|v|v!=*name);} else {if pinned.len()==4{pinned.remove(0);} pinned.push((**name).clone());}
                }
            }
        } else if tab==2 {
            let rows=&log_rows[selected];
            let end=rows.partition_point(|&i|s.rows[i].time.is_none_or(|v|v<=t));
            let filtered:Vec<_>=rows[..end].iter().rev().filter_map(|&i|{
                let row=&s.rows[i];
                let message=dashboard::event_title(row);
                (filter.is_empty()||format!("{} {} {}",row.kind,row.text("level"),message).to_lowercase().contains(&filter)).then_some((row,message))
            }).collect();
            let count=((h-90.0)/40.0).max(1.0) as usize;
            scroll=scroll.min(filtered.len().saturating_sub(count));
            label(&format!("{} events through cursor | click to seek",filtered.len()),sx,83.0,15.0,LIGHTGRAY);
            for (i,(row,msg)) in filtered.iter().skip(scroll).take(count).enumerate(){
                let y=90.0+i as f32*40.0;
                let c=match row.text("level"){"ERROR"=>RED,"WARN"=>ORANGE,_=>SKYBLUE};
                if button(&format!("{:.3}s | {} | {}",row.time.unwrap_or(0.0),row.text("level"),row.kind),sx,y,side-20.0,false){
                    if let Some(time)=row.time{t=time;play=false;}
                }
                label(&trim(msg,((side-25.0)/7.0) as usize),sx+4.0,y+36.0,14.0,c);
            }
        } else {
            // Latest row per stream plus untimed metadata, including build provenance.
            let mut records:Vec<String>=Vec::new();
            for r in s.rows.iter().filter(|r|r.time.is_none() || r.kind=="BUILD") {
                records.push(format!("{} (line {})",r.kind,r.line));
                records.extend(r.fields.iter().map(|(k,v)|format!("  {k}: {v}")));
            }
            for key in s.streams.keys() {
                if let Some(r)=s.latest(key,t) {
                    records.push(format!("{key} @ {:.3}s",r.time.unwrap_or(0.0)));
                    records.extend(r.fields.iter().map(|(k,v)|format!("  {k}: {v}")));
                }
            }
            records.retain(|r|r.to_lowercase().contains(&filter));
            scroll=scroll.min(records.len().saturating_sub(capacity));
            label("Latest samples / metadata",sx,83.0,15.0,LIGHTGRAY);
            for (i,row) in records.iter().skip(scroll).take(capacity).enumerate(){
                label(&trim(row,((side-20.0)/7.0) as usize),sx,107.0+i as f32*23.0,15.0,if row.starts_with("  "){LIGHTGRAY}else{SKYBLUE});
            }
        }
        if change_session {selected=(selected+1)%sessions.len();t=0.0;play=false;scroll=0;pan=Vec3::ZERO;field_layout=initial_layout;pinned=dashboard::preset(&sessions[selected],0);}
        next_frame().await;
    }
}
