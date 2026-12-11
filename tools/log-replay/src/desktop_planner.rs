//! JerryIO-style native field canvas. Geometry is shared with the agent interface.
use egui_macroquad::egui as eg;
use eg::{Color32,Pos2,Vec2,Stroke};
use ozton_hub::{planner::{Plan,Route,Segment,Point},project::Config};
use crate::theme;
use std::path::PathBuf;
#[derive(Clone,Copy,PartialEq,Eq)]
enum Handle{Start,End(usize),Control1(usize),Control2(usize)}
pub struct Planner{
    plan:Plan,route:usize,selected:Handle,path:Option<PathBuf>,dirty:bool,
    undo:Vec<Plan>,redo:Vec<Plan>,drag:bool,zoom:f32,pan:Vec2,
    cubic:bool,show_footprint:bool,show_samples:bool,feet:bool,message:String,
    pending_load:Option<PathBuf>,
}
impl Default for Planner{fn default()->Self{Self{plan:Plan::default(),route:0,selected:Handle::Start,path:None,dirty:false,undo:vec![],redo:vec![],drag:false,zoom:1.0,pan:Vec2::ZERO,cubic:true,show_footprint:true,show_samples:false,feet:false,message:String::new(),pending_load:None}}}
impl Planner{
    fn checkpoint(&mut self){self.undo.push(self.plan.clone());if self.undo.len()>100{self.undo.remove(0);}self.redo.clear();self.dirty=true;}
    fn normalize(&mut self){self.route=self.route.min(self.plan.routes.len().saturating_sub(1));self.selected=Handle::Start;}
    fn undo(&mut self){if let Some(p)=self.undo.pop(){self.redo.push(std::mem::replace(&mut self.plan,p));self.normalize();self.dirty=true;}}
    fn redo(&mut self){if let Some(p)=self.redo.pop(){self.undo.push(std::mem::replace(&mut self.plan,p));self.normalize();self.dirty=true;}}
    fn load(&mut self,path:PathBuf){match Plan::load(&path){Ok(plan)=>{self.plan=plan;self.path=Some(path);self.undo.clear();self.redo.clear();self.normalize();self.dirty=false;self.message="Plan opened".into();},Err(e)=>self.message=e}}
    fn save(&mut self,as_new:bool){
        let path=if as_new||self.path.is_none(){rfd::FileDialog::new().set_file_name("route.plan.json").add_filter("Ozton plan",&["json"]).save_file()}else{self.path.clone()};
        if let Some(p)=path{match crate::write_json(&p,&self.plan){Ok(())=>{self.path=Some(p);self.dirty=false;self.message="Plan saved".into();},Err(e)=>self.message=e}}
    }
    fn export(&mut self){
        match self.plan.rust(){Ok(code)=>{if let Some(p)=rfd::FileDialog::new().set_file_name("planned_paths.rs").add_filter("Rust",&["rs"]).save_file(){match std::fs::write(&p,code){Ok(())=>self.message=format!("Exported {}",p.display()),Err(e)=>self.message=e.to_string()}}},Err(e)=>self.message=e}
    }
    fn point(&self,h:Handle)->Point{
        let r=&self.plan.routes[self.route];
        match h{Handle::Start=>r.start,Handle::End(i)=>r.segments[i].end(),
            Handle::Control1(i)=>match r.segments[i]{Segment::Cubic{control1,..}=>control1,_=>r.start_of(i)},
            Handle::Control2(i)=>match r.segments[i]{Segment::Cubic{control2,..}=>control2,_=>r.segments[i].end()}}
    }
    fn set_point(&mut self,h:Handle,p:Point){
        let r=&mut self.plan.routes[self.route];match h{
            Handle::Start=>r.set_start(p),Handle::End(i)=>r.set_end(i,p),
            Handle::Control1(i)=>if let Segment::Cubic{control1,..}=&mut r.segments[i]{*control1=p},
            Handle::Control2(i)=>if let Segment::Cubic{control2,..}=&mut r.segments[i]{*control2=p}
        }
    }
    fn handles(&self)->Vec<Handle>{
        let mut result=vec![Handle::Start];for(i,s)in self.plan.routes[self.route].segments.iter().enumerate(){
            if matches!(s,Segment::Cubic{..}){result.extend([Handle::Control1(i),Handle::Control2(i)]);}
            result.push(Handle::End(i));
        }result
    }
    pub fn ui(&mut self,ctx:&eg::Context,cfg:&Config){
        let keyboard=!ctx.wants_keyboard_input();
        if keyboard&&ctx.input(|i|i.modifiers.command&&i.key_pressed(eg::Key::Z)){if ctx.input(|i|i.modifiers.shift){self.redo();}else{self.undo();}}
        if keyboard&&ctx.input(|i|i.modifiers.command&&i.key_pressed(eg::Key::S)){self.save(false);}
        eg::TopBottomPanel::top("planner_toolbar").show(ctx,|ui|{
            ui.horizontal_wrapped(|ui|{
                theme::eyebrow(ui,"PATH PLANNER");
                if ui.button("Open plan").clicked(){if let Some(p)=rfd::FileDialog::new().add_filter("Plan JSON",&["json"]).pick_file(){if self.dirty{self.pending_load=Some(p);}else{self.load(p);}}}
                if ui.button(if self.dirty{"Save *"}else{"Save"}).clicked(){self.save(false);}
                if ui.button("Save as").clicked(){self.save(true);}
                if ui.add_enabled(!self.undo.is_empty(),eg::Button::new("Undo")).clicked(){self.undo();}
                if ui.add_enabled(!self.redo.is_empty(),eg::Button::new("Redo")).clicked(){self.redo();}
                ui.separator();if theme::primary(ui,"Export Rust").clicked(){self.export();}
                if ui.button("Copy Rust").clicked(){match self.plan.rust(){Ok(code)=>{ctx.copy_text(code);self.message="Host-side Rust copied".into();},Err(e)=>self.message=e}}
            });
            ui.horizontal_wrapped(|ui|{
                ui.selectable_value(&mut self.cubic,true,"Cubic");ui.selectable_value(&mut self.cubic,false,"Line");
                ui.checkbox(&mut self.show_footprint,"Chassis footprint");ui.checkbox(&mut self.show_samples,"Samples");ui.checkbox(&mut self.feet,"Inches");
                if ui.button("Fit field").clicked(){self.zoom=1.0;self.pan=Vec2::ZERO;}
                ui.label(&self.message);
            });
        });
        eg::SidePanel::left("planner_tree").resizable(true).default_width(190.0).show(ctx,|ui|{
            theme::eyebrow(ui,"PATH TREE");
            if theme::primary(ui,"Add path").clicked()&&self.plan.routes.len()<100{self.checkpoint();let name=format!("Path {}",self.plan.routes.len()+1);self.plan.routes.push(Route{name,..Default::default()});self.route=self.plan.routes.len()-1;self.selected=Handle::Start;}
            eg::ScrollArea::vertical().show(ui,|ui|{
                for i in 0..self.plan.routes.len(){
                    let label=self.plan.routes[i].name.clone();
                    if theme::tile(ui,&label,i==self.route,false).clicked(){self.route=i;self.selected=Handle::Start;}
                    if i==self.route{
                        if ui.selectable_label(self.selected==Handle::Start,"Start").clicked(){self.selected=Handle::Start;}
                        for j in 0..self.plan.routes[i].segments.len(){
                            let kind=if matches!(self.plan.routes[i].segments[j],Segment::Cubic{..}){"Cubic"}else{"Line"};
                            if ui.selectable_label(self.selected==Handle::End(j),format!("{:02}  {kind}",j+1)).clicked(){self.selected=Handle::End(j);}
                        }
                    }
                }
            });
        });
        eg::SidePanel::right("planner_control").resizable(true).default_width(285.0).show(ctx,|ui|{
            eg::ScrollArea::vertical().show(ui,|ui|self.inspector(ui,cfg));
        });
        eg::CentralPanel::default().show(ctx,|ui|self.canvas(ui,cfg));
        if let Some(path)=self.pending_load.clone(){
            let mut action=0;eg::Window::new("Unsaved path changes").collapsible(false).show(ctx,|ui|{ui.label("Discard unsaved edits and open the selected plan?");ui.horizontal(|ui|{if ui.button("Discard and open").clicked(){action=1;}if ui.button("Cancel").clicked(){action=2;}});});
            if action!=0{self.pending_load=None;if action==1{self.load(path);}}
        }
    }
    fn inspector(&mut self,ui:&mut eg::Ui,cfg:&Config){
        let p=theme::Palette::from_ui(ui);
        theme::eyebrow(ui,"ROUTE CONFIGURATION");
        let r=&self.plan.routes[self.route];
        let mut name=r.name.clone();let mut spacing=r.spacing_m;
        if ui.text_edit_singleline(&mut name).changed(){self.checkpoint();self.plan.routes[self.route].name=name;}
        if ui.add(eg::DragValue::new(&mut spacing).speed(0.001).range(0.001..=1.0).prefix("Spacing ").suffix(" m").fixed_decimals(3)).changed(){self.checkpoint();self.plan.routes[self.route].spacing_m=spacing;}
        let samples=self.plan.routes[self.route].samples();
        match samples{Ok(pts)=>{
            let length=pts.windows(2).map(|p|p[0].distance(p[1])).sum::<f64>();
            theme::metric(ui,"Path length",&format!("{length:.3} m"),p.accent);
            ui.label(format!("{} samples / 4096",pts.len()));
            let outside=pts.iter().filter(|q|q.x.abs()>cfg.width_m as f64/2.0||q.y.abs()>cfg.length_m as f64/2.0).count();
            if outside>0{ui.colored_label(p.red,format!("{outside} center samples outside field"));}
        },Err(e)=>{ui.colored_label(p.yellow,e);}}
        ui.separator();theme::eyebrow(ui,"SELECTED CONTROL");
        ui.label(match self.selected{Handle::Start=>"START".into(),Handle::End(i)=>format!("END {}",i+1),Handle::Control1(i)=>format!("HANDLE {}A",i+1),Handle::Control2(i)=>format!("HANDLE {}B",i+1)});
        let mut point=self.point(self.selected);
        let unit=if self.feet{0.0254}else{1.0};let suffix=if self.feet{" in"}else{" m"};
        let mut x=point.x/unit;let mut y=point.y/unit;
        let a=ui.add(eg::DragValue::new(&mut x).speed(0.003/unit).prefix("X right ").suffix(suffix).fixed_decimals(3)).changed();
        let b=ui.add(eg::DragValue::new(&mut y).speed(0.003/unit).prefix("Y forward ").suffix(suffix).fixed_decimals(3)).changed();
        if a||b{point=Point::new(x*unit,y*unit);self.checkpoint();self.set_point(self.selected,point);}
        let segment=match self.selected{Handle::Start=>None,Handle::End(i)|Handle::Control1(i)|Handle::Control2(i)=>Some(i)};
        if let Some(i)=segment{
            let cubic=matches!(self.plan.routes[self.route].segments[i],Segment::Cubic{..});
            if ui.button(if cubic{"Convert to line"}else{"Convert to cubic"}).clicked(){self.checkpoint();self.plan.routes[self.route].toggle(i);self.selected=Handle::End(i);}
            if ui.button("Split segment").clicked(){self.checkpoint();self.plan.routes[self.route].split(i,0.5);self.selected=Handle::End(i);}
            if cubic{ui.horizontal(|ui|{if ui.button("Handle A").clicked(){self.selected=Handle::Control1(i);}if ui.button("Handle B").clicked(){self.selected=Handle::Control2(i);}});}
            if ui.button("Delete segment").clicked(){self.checkpoint();self.plan.routes[self.route].segments.remove(i);self.selected=Handle::Start;}
        }
        if self.plan.routes.len()>1&&ui.button("Delete selected path").clicked(){self.checkpoint();self.plan.routes.remove(self.route);self.normalize();}
        ui.separator();ui.label("Left click: append selected segment type. Drag: edit controls. Middle drag: pan. Scroll: zoom.");
        ui.label("Heading follows the path tangent (Ozton CCW from +Y). Speed profile is generated by Ozton on the host with your actual limits.");
        ui.colored_label(p.dim,"Footprints are geometric previews, not collision guarantees. Goal contact may be intentional.");
    }
    fn canvas(&mut self,ui:&mut eg::Ui,cfg:&Config){
        let p=theme::Palette::from_ui(ui);
        let (rect,response)=ui.allocate_exact_size(ui.available_size().max(Vec2::splat(10.0)),eg::Sense::click_and_drag());
        let painter=ui.painter().with_clip_rect(rect);
        let w=cfg.width_m.max(0.1);let l=cfg.length_m.max(0.1);
        let scale=((rect.width()-44.0).max(20.0)/w).min((rect.height()-44.0).max(20.0)/l);
        let hover=response.hovered();let mouse=ui.input(|i|i.pointer.hover_pos());
        if hover{
            let delta=ui.input(|i|i.pointer.delta());let wheel=ui.input(|i|i.raw_scroll_delta.y);
            if ui.input(|i|i.pointer.middle_down()){self.pan+=delta;}
            if wheel!=0.0{let old=self.zoom;self.zoom=(self.zoom*(wheel*0.002).exp()).clamp(0.5,8.0);if let Some(m)=mouse{self.pan+=(m-rect.center()-self.pan)*(1.0-self.zoom/old);}}
        }
        let origin=rect.center()+self.pan;let s=scale*self.zoom;
        let pos=|q:Point|origin+Vec2::new(q.x as f32*s,-q.y as f32*s);
        let inverse=|q:Pos2|Point::new(((q.x-origin.x)/s)as f64,((origin.y-q.y)/s)as f64);
        let bounds=eg::Rect::from_two_pos(pos(Point::new(-w as f64/2.0,-l as f64/2.0)),pos(Point::new(w as f64/2.0,l as f64/2.0)));
        painter.rect_filled(rect,0.0,p.deep);
        painter.rect_filled(bounds,0.0,theme::rgb(0x383a40));
        for i in 0..6{for j in 0..6{let r=eg::Rect::from_min_size(bounds.min+Vec2::new(i as f32*bounds.width()/6.0,j as f32*bounds.height()/6.0),bounds.size()/6.0);
            painter.rect_filled(r.shrink(0.8),0.0,if(i+j)%2==0{theme::rgb(0x383a40)}else{theme::rgb(0x34363b)});
        }}
        painter.rect_stroke(bounds,0.0,Stroke::new(5.0,theme::rgb(0xa0a4ac)),eg::StrokeKind::Outside);
        let line=|a:Point,b:Point,col:Color32,width:f32|painter.line_segment([pos(a),pos(b)],Stroke::new(width,col));
        if cfg.override_goals{
            for(x,y,col)in crate::scene::GOAL_LOCATIONS{let center=pos(Point::new(x,y));painter.circle_filled(center,(0.07125*s).max(2.0),col);painter.circle_stroke(center,(0.07125*s).max(2.0),Stroke::new(1.0,Color32::WHITE));}
            let a=0.299;for (x,y,u,v)in [(-a,-a,a,-a),(a,-a,a,a),(a,a,-a,a),(-a,a,-a,-a)]{line(Point::new(x,y),Point::new(u,v),Color32::LIGHT_GRAY,1.5);}
            for side in [-1.0,1.0]{for along in [-1.0,1.0]{let q=pos(Point::new(side*1.7342,along*1.4926));painter.rect_filled(eg::Rect::from_center_size(q,Vec2::new(0.095*s,0.107*s)),0.0,Color32::GRAY);}}
        }
        for o in &cfg.obstacles{let center=pos(Point::new(o.x_m as f64,o.y_m as f64));painter.rect_filled(eg::Rect::from_center_size(center,Vec2::new(o.width_m*s,o.length_m*s)),0.0,theme::rgb(0x86634a));}
        // Draw all authored routes; only the active route has interactive handles.
        for(i,r)in self.plan.routes.iter().enumerate(){
            for(j,seg)in r.segments.iter().enumerate(){
                let a=r.start_of(j);let points=(0..=64).map(|k|pos(seg.eval(a,k as f64/64.0))).collect::<Vec<_>>();
                painter.add(eg::Shape::line(points,Stroke::new(if i==self.route{3.0}else{1.5},if i==self.route{p.accent}else{p.dim})));
            }
            if self.show_samples{if let Ok(points)=r.samples(){for q in points{painter.circle_filled(pos(q),1.6,p.text);}}}
        }
        let route=&self.plan.routes[self.route];
        for(i,seg)in route.segments.iter().enumerate(){if let Segment::Cubic{control1,control2,end}=*seg{line(route.start_of(i),control1,p.dim,1.0);line(end,control2,p.dim,1.0);}}
        let handles=self.handles();
        for h in &handles{let center=pos(self.point(*h));let endpoint=matches!(h,Handle::Start|Handle::End(_));painter.circle_filled(center,if endpoint{6.0}else{4.0},if *h==self.selected{Color32::WHITE}else{p.accent});painter.circle_stroke(center,if endpoint{7.0}else{5.0},Stroke::new(1.0,p.deep));}
        if self.show_footprint{
            let q=self.point(self.selected);
            let direction=match self.selected{Handle::Start=>route.segments.first().map(|seg|seg.eval(route.start,0.01).sub(route.start)),Handle::End(i)=>Some(route.segments[i].end().sub(route.segments[i].eval(route.start_of(i),0.99))),_=>None};
            if let Some(d)=direction.filter(|d|d.x.hypot(d.y)>1e-9){
                let n=d.x.hypot(d.y);let forward=d.mul(1.0/n);let right=Point::new(forward.y,-forward.x);
                let center=q.add(right.mul(cfg.robot_center_right_m as f64)).add(forward.mul(cfg.robot_center_forward_m as f64));
                let a=cfg.robot_width_m as f64/2.0;let b=cfg.robot_length_m as f64/2.0;
                let corners=[(-a,-b),(a,-b),(a,b),(-a,b),(-a,-b)].map(|(x,y)|pos(center.add(right.mul(x)).add(forward.mul(y))));
                let outside=corners.iter().any(|v|!bounds.contains(*v));
                painter.add(eg::Shape::line(corners.to_vec(),Stroke::new(2.0,if outside{p.red}else{p.green})));
                line(q,q.add(forward.mul(b+0.08)),p.green,2.0);
            }
        }
        let nearest=mouse.and_then(|m|handles.iter().copied().min_by(|a,b|pos(self.point(*a)).distance(m).total_cmp(&pos(self.point(*b)).distance(m))).filter(|h|pos(self.point(*h)).distance(m)<11.0));
        let pressed=ui.input(|i|i.pointer.primary_pressed());
        if hover&&pressed{if let Some(h)=nearest{self.selected=h;self.checkpoint();self.drag=true;}}
        if self.drag{
            if ui.input(|i|i.pointer.primary_down()){if let Some(m)=mouse{self.set_point(self.selected,inverse(m));}}
            else{self.drag=false;}
        }else if response.clicked()&&nearest.is_none(){if let Some(m)=mouse.filter(|m|bounds.contains(*m)){self.checkpoint();let r=&mut self.plan.routes[self.route];r.append(inverse(m),self.cubic);self.selected=Handle::End(r.segments.len()-1);}}
        if response.secondary_clicked()&&nearest.is_none(){if let Some(m)=mouse.filter(|m|bounds.contains(*m)){self.checkpoint();let r=&mut self.plan.routes[self.route];r.append(inverse(m),false);self.selected=Handle::End(r.segments.len()-1);}}
        painter.text(rect.min+Vec2::new(10.0,10.0),eg::Align2::LEFT_TOP,"TOP / +Y FORWARD",eg::FontId::monospace(13.0),p.dim);
    }
}
