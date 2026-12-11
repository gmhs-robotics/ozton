//! Interactive replay controls, plots and native 3D viewport.
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use crate::{log::Session,scene,models,theme};
use ozton_hub::analysis;
use serde_json::Value;
pub struct Replay{
    pub t:f64,play:bool,speed:f64,top:bool,follow:bool,future:bool,ranges:bool,models:bool,
    layers:[bool;5],layout:scene::FieldLayout,az:f32,pitch:f32,distance:f32,pan:Vec3,
    mouse:Option<(f32,f32)>,tab:usize,filter:String,pinned:Vec<String>,init:bool,record_limit:usize,
}
impl Default for Replay{
    fn default()->Self{Self{t:0.0,play:false,speed:1.0,top:false,follow:false,future:false,ranges:true,models:true,layers:[true,true,true,false,false],layout:scene::FieldLayout::Match,az:0.7,pitch:0.95,distance:5.5,pan:Vec3::ZERO,mouse:None,tab:0,filter:String::new(),pinned:vec![],init:false,record_limit:200}}
}
impl Replay{
    pub fn reset(&mut self){*self=Self::default();}
    pub fn toolbar(&mut self,ui:&mut eg::Ui){
        ui.toggle_value(&mut self.top,"Top");if ui.toggle_value(&mut self.follow,"Follow").changed(){self.pan=Vec3::ZERO;}
        ui.toggle_value(&mut self.future,"Future trail");ui.toggle_value(&mut self.ranges,"Measured ranges");ui.toggle_value(&mut self.models,"CAD field");
        eg::ComboBox::from_id_salt("field_mode").selected_text(self.layout.label()).show_ui(ui,|ui|{for mode in [scene::FieldLayout::Match,scene::FieldLayout::Skills,scene::FieldLayout::Empty]{ui.selectable_value(&mut self.layout,mode,mode.label());}});
        if ui.button("Reset camera").clicked(){self.az=0.7;self.pitch=0.95;self.distance=5.5;self.pan=Vec3::ZERO;self.top=false;self.follow=false;}
        ui.separator();for(i,name)in scene::NAMES.iter().enumerate(){ui.checkbox(&mut self.layers[i],*name);}
    }
    pub fn camera_input(&mut self,ui:&eg::Ui,response:&eg::Response,rect:eg::Rect){
        let current=ui.input(|i|i.pointer.hover_pos()).map(|p|(p.x,p.y));
        if let (Some((x,y)),Some((px,py)))=(current,self.mouse){
            if response.hovered()||response.dragged(){
                let dx=x-px;let dy=y-py;
                let (right,up)=self.axes();
                let scale=if self.top{self.distance/rect.height()}else{2.0*self.distance*(22.5_f32.to_radians()).tan()/rect.height()};
                let (mid,right_button,shift,wheel)=ui.input(|i|(i.pointer.middle_down(),i.pointer.secondary_down(),i.modifiers.shift,i.raw_scroll_delta.y));
                if mid||(right_button&&shift){self.pan+=(-right*dx+up*dy)*scale;}
                else if right_button&&!self.top{self.az-=dx*0.008;self.pitch=(self.pitch+dy*0.008).clamp(0.12,1.54);}
                if wheel!=0.0{let before=self.distance;self.distance=(before*(-wheel*0.002).exp()).clamp(0.5,30.0);
                    let delta=(before-self.distance)*if self.top{1.0}else{2.0*(22.5_f32.to_radians()).tan()}/rect.height();
                    self.pan+=(right*(x-rect.center().x)+up*(rect.center().y-y))*delta;}
            }
        }
        self.mouse=current;
    }
    fn axes(&self)->(Vec3,Vec3){
        if self.top{(Vec3::X,vec3(0.0,0.0,-1.0))}
        else{(vec3(self.az.cos(),0.0,-self.az.sin()),vec3(-self.pitch.sin()*self.az.sin(),self.pitch.cos(),-self.pitch.sin()*self.az.cos()))}
    }
    pub fn render(&self,rect:eg::Rect,s:&Session,cfg:&scene::Config,assets:Option<&models::Assets>,setup:bool,field_preview:bool){
        if rect.width()<2.0||rect.height()<2.0{return;}
        // egui points and Macroquad screen coordinates may differ on HiDPI screens.
        let scale=screen_dpi_scale();
        let x=(rect.min.x*scale) as i32;let y=((screen_height()-rect.max.y)*scale) as i32;
        let w=(rect.width()*scale) as i32;let h=(rect.height()*scale) as i32;
        let target=if self.follow{scene::estimate_at(s,self.t).map_or(Vec3::ZERO,|p|scene::ground(p.x,p.y,0.0))}else{Vec3::ZERO}+self.pan;
        let position=if self.top{target+vec3(0.0,self.distance,0.0)}else{target+vec3(self.distance*self.pitch.cos()*self.az.sin(),self.distance*self.pitch.sin(),self.distance*self.pitch.cos()*self.az.cos())};
        set_camera(&Camera3D{position,target,up:if self.top{vec3(0.0,0.0,-1.0)}else{Vec3::Y},projection:if self.top{Projection::Orthographics}else{Projection::Perspective},fovy:if self.top{self.distance}else{45.0_f32.to_radians()},z_near:0.05,z_far:80.0,aspect:Some(rect.width()/rect.height()),viewport:Some((x,y,w,h)),..Default::default()});
        scene::draw(s,cfg,self.t,&self.layers,self.future,self.ranges,if self.models{assets}else{None},if setup{scene::FieldLayout::Empty}else if field_preview{scene::FieldLayout::Match}else{self.layout});
        if setup {scene::draw_setup(cfg);}
        set_default_camera();
        if !setup && !field_preview && s.latest("LOCALIZATION_REGISTER",self.t).is_none(){draw_text("UNREGISTERED / no field pose",rect.min.x+10.0,rect.min.y+25.0,18.0,ORANGE);}
    }
    pub fn timeline(&mut self,ui:&mut eg::Ui,s:&Session){
        if !self.init{
            self.init=true;self.pinned=["LOCALIZATION_POSE [source=estimate].x_m","LOCALIZATION_POSE [source=estimate].y_m","LOCALIZATION.forward_mps"].into_iter().filter(|k|s.series.contains_key(*k)).map(str::to_owned).collect();
        }
        if self.play{self.t=(self.t+get_frame_time() as f64*self.speed).min(s.duration);if self.t>=s.duration{self.play=false;}}
        let p=theme::Palette::from_ui(ui);
        ui.horizontal(|ui|{
            if theme::primary(ui,if self.play{"Pause"}else{"Play"}).clicked(){if self.t>=s.duration{self.t=0.0;}self.play=!self.play;}
            if ui.button("Start").clicked(){self.t=0.0;self.play=false;}
            if ui.button("Registration").clicked(){if let Some(r)=s.latest("LOCALIZATION_REGISTER",s.duration){self.t=r.time.unwrap_or(0.0);self.play=false;}}
            eg::ComboBox::from_id_salt("speed").selected_text(format!("{}×",self.speed)).show_ui(ui,|ui|{for speed in [0.25,0.5,1.0,2.0,4.0,8.0]{ui.selectable_value(&mut self.speed,speed,format!("{speed}×"));}});
            ui.label(eg::RichText::new(format!("{:.3}",self.t)).size(32.0).color(p.accent));ui.label(eg::RichText::new(format!("/ {:.3} S",s.duration)).color(p.dim));
        });
        if ui.add(eg::Slider::new(&mut self.t,0.0..=s.duration.max(0.001)).show_value(false).trailing_fill(true)).changed(){self.play=false;}
        let(rect,response)=ui.allocate_exact_size(eg::vec2(ui.available_width(),18.0),eg::Sense::click());
        ui.painter().rect_filled(rect,0.0,p.deep);ui.painter().rect_stroke(rect,0.0,eg::Stroke::new(1.0,p.border),eg::StrokeKind::Inside);
        for r in s.rows.iter().filter(|r|analysis::event(r)){
            if let Some(t)=r.time{let x=eg::lerp(rect.x_range(),(t/s.duration.max(0.001)) as f32);ui.painter().line_segment([eg::pos2(x,rect.top()),eg::pos2(x,rect.bottom())],eg::Stroke::new(1.0,if r.kind=="SD_GAP"{p.red}else{p.accent}));}
        }
        let cursor=eg::lerp(rect.x_range(),(self.t/s.duration.max(0.001)).clamp(0.0,1.0) as f32);ui.painter().line_segment([eg::pos2(cursor,rect.top()),eg::pos2(cursor,rect.bottom())],eg::Stroke::new(2.0,p.text));
        if let Some(p)=response.interact_pointer_pos().filter(|_|response.clicked()){self.t=((p.x-rect.left())/rect.width()).clamp(0.0,1.0) as f64*s.duration;self.play=false;}
        eg::ScrollArea::vertical().show(ui,|ui|{
            for (index,name) in self.pinned.iter().enumerate(){
                if let Some(points)=s.series.get(name){
                    ui.label(eg::RichText::new(name).color(p.dim).size(13.0));
                    // Bounded preview; bucket min/max so brief extrema are not lost.
                    let mut reduced=Vec::new();let chunk=(points.len()/1500).max(1);
                    for group in points.chunks(chunk){if let(Some(min),Some(max))=(group.iter().min_by(|a,b|a[1].total_cmp(&b[1])),group.iter().max_by(|a,b|a[1].total_cmp(&b[1]))){if min[0]<=max[0]{reduced.push(*min);reduced.push(*max);}else{reduced.push(*max);reduced.push(*min);}}}
                    egui_plot::Plot::new(name).height(95.0).show(ui,|plot|{plot.line(egui_plot::Line::new(egui_plot::PlotPoints::from(reduced)).color([p.accent,p.blue,p.green,p.red][index%4]).width(1.5));plot.vline(egui_plot::VLine::new(self.t).color(p.text));});
                }
            }
        });
    }
    pub fn inspector(&mut self,ui:&mut eg::Ui,s:&Session,report:&Value){
        let p=theme::Palette::from_ui(ui);
        theme::eyebrow(ui,"LIVE TELEMETRY / RECORDED");ui.heading("INSPECTOR");theme::tabs(ui,&mut self.tab,&["Brain","Graphs","Events","Records","Run"]);
        ui.text_edit_singleline(&mut self.filter);let filter=self.filter.to_lowercase();
        eg::ScrollArea::vertical().show(ui,|ui|match self.tab{
            0=>{
                theme::metric(ui,"Replay cursor",&format!("{:.3}s",self.t),p.accent);let registered=s.latest("LOCALIZATION_REGISTER",self.t).is_some();ui.colored_label(if registered{p.green}else{p.yellow},if registered{"FIELD REGISTERED"}else{"UNREGISTERED"});
                ui.heading("Smart ports");eg::Grid::new("port_grid").num_columns(7).show(ui,|ui|{
                    for port in 1..=21{
                        let row=s.streams.keys().filter_map(|k|s.latest(k,self.t)).filter(|r|r.num("port")==Some(port as f64)).max_by(|a,b|a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)));
                        let color=match row{Some(r) if self.t-r.time.unwrap_or(self.t)>1.0=>p.dim,Some(r) if r.text("read_ok")=="false"=>p.red,Some(r) if r.kind=="MOTOR"=>p.blue,Some(_)=>p.green,None=>p.dimmer};
                        ui.add(eg::Button::new(eg::RichText::new(format!("{port:02}")).color(color)).fill(p.deep).stroke(eg::Stroke::new(1.0,color)).min_size(eg::vec2(32.0,30.0))).on_hover_text(row.map(|r|r.kind.clone()).unwrap_or("No telemetry".into()));
                        if port%7==0{ui.end_row();}
                    }
                });
                for kind in ["BATTERY","LOCALIZATION","TRACKING_UPDATE","MCL"]{ui.collapsing(kind,|ui|{if let Some(r)=s.latest(kind,self.t){for(k,v)in &r.fields{ui.label(format!("{k}: {v}"));}}else{ui.label("No sample");}});}
                ui.heading("Measured ranges");
                for index in 0..4{if let Some(r)=s.latest(&format!("LOCALIZATION_RANGE [index={index}]"),self.t){let c=scene::range_color(&index.to_string());ui.colored_label(eg::Color32::from_rgb((c.r*255.0) as u8,(c.g*255.0) as u8,(c.b*255.0) as u8),format!("{index}: {} m · {}",r.text("distance_m"),r.text("status")));}}
            }
            1=>{ui.label("Select numeric channels to display in the timeline.");for key in s.series.keys().filter(|k|k.to_lowercase().contains(&filter)){let mut selected=self.pinned.contains(key);if ui.checkbox(&mut selected,key).changed(){if selected{self.pinned.push(key.clone());}else{self.pinned.retain(|p|p!=key);}}}}
            2=>{for r in s.rows.iter().filter(|r|analysis::event(r)){let title=analysis::event_title(r);if !title.to_lowercase().contains(&filter){continue;}if ui.button(format!("{:.3}  {title}",r.time.unwrap_or(0.0))).clicked(){self.t=r.time.unwrap_or(0.0);self.play=false;}}}
            3=>{for key in s.streams.keys().filter(|k|k.to_lowercase().contains(&filter)).take(self.record_limit){if let Some(r)=s.latest(key,self.t){ui.collapsing(key,|ui|{for(k,v)in &r.fields{ui.label(format!("{k}: {v}"));}});}}if ui.button("Show more streams").clicked(){self.record_limit+=200;}}
            _=>crate::value_ui(ui,report),
        });
    }
}
