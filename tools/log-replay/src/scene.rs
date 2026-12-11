use crate::log::{Row, Session};
use macroquad::prelude::*;
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldLayout { Match, Skills, Empty }
impl FieldLayout {
    pub fn label(self)->&'static str {match self{Self::Match=>"Match",Self::Skills=>"Skills",Self::Empty=>"Empty"}}
    pub fn next(self)->Self {match self{Self::Match=>Self::Skills,Self::Skills=>Self::Empty,Self::Empty=>Self::Match}}
}
#[derive(Clone, Deserialize)]
#[serde(default)]
pub struct Config {
    pub width_m: f32, pub length_m: f32,
    pub robot_width_m: f32, pub robot_length_m: f32, pub robot_height_m: f32,
    pub clockwise_heading: bool, pub override_goals: bool,
    pub sensors: BTreeMap<String, Mount>, pub obstacles: Vec<Obstacle>,
    pub asset_dir: Option<String>, pub initial_objects: bool,
    pub auto_survey_mounts: bool, pub range_max_age_s: f64,
}
#[derive(Clone, Deserialize)]
pub struct Mount { right_m: f32, forward_m: f32, bearing_deg: f32, height_m: f32 }
#[derive(Clone, Deserialize)]
pub struct Obstacle { x_m: f32, y_m: f32, width_m: f32, length_m: f32, height_m: f32 }
impl Default for Config {
    fn default() -> Self {
        Self { width_m: 3.5664, length_m: 3.5664, robot_width_m: 0.38,
            robot_length_m: 0.38, robot_height_m: 0.35, clockwise_heading: false,
            override_goals: true, sensors: BTreeMap::new(), obstacles: Vec::new(),
            asset_dir: None, initial_objects: true, auto_survey_mounts: true, range_max_age_s: 0.5 }
    }
}
impl Config {
    pub fn for_session(&self,s:&Session)->Self {
        let mut cfg=self.clone();
        if !cfg.auto_survey_mounts || !cfg.sensors.is_empty(){return cfg;}
        let known=s.rows.iter().find(|r|r.kind=="BUILD").is_some_and(|r|r.text("application")=="override"&&matches!(r.text("commit"),
            "6961eacdd48eeb222ebafaef64132ce257961dcf"|"9deab4545837c769bba40088ef62efa8f60612ae"|"31e8f7ff87a7f21d226b92decdfe97e2f14c31fd"));
        if known {
            // Historical Override survey, rebased from CAD to the measured pivot (-1.46 in forward).
            // Bearings in this JSON API are CCW from +Y, as in Ozton.
            for (i,(right,forward,up,bearing)) in [(5.174094,-0.054914,8.125,-90.0),(-5.174094,-0.054914,8.125,90.0),
                (5.5,1.624291,3.61811,0.0),(-6.5,-0.685898,3.61811,180.0)].into_iter().enumerate() {
                cfg.sensors.insert(i.to_string(),Mount{right_m:right*0.0254,forward_m:(forward+1.46)*0.0254,height_m:up*0.0254,bearing_deg:bearing});
            }
        }
        cfg
    }
}
#[derive(Clone, Copy)]
pub struct Pose { pub x: f32, pub y: f32, h: f32 }
impl Pose {
    fn read(row: &Row, prefix: &str) -> Option<Self> {
        let get = |k: &str| row.num(&format!("{prefix}{k}")).map(|v| v as f32).filter(|v| v.is_finite());
        Some(Self { x: get("x_m")?, y: get("y_m")?, h: get("heading_rad")? })
    }
    fn at(self, right: f32, forward: f32, height: f32, cfg: &Config) -> Vec3 {
        let a = if cfg.clockwise_heading { self.h } else { -self.h };
        let (s,c) = a.sin_cos();
        ground(self.x + right*c + forward*s, self.y - right*s + forward*c,height)
    }
}
pub fn ground(x: f32, y: f32, h: f32) -> Vec3 { vec3(x,h,-y) }
fn line(a: Vec3,b: Vec3,c: Color) { draw_line_3d(a,b,c); }
pub fn path_color(i: usize) -> Color { [SKYBLUE, ORANGE, LIME, MAGENTA, YELLOW, PINK][i%6] }
pub const POSES: [&str; 5] = ["LOCALIZATION_POSE [source=estimate]", "LOCALIZATION_POSE [source=odometry]",
    "LOCALIZATION_POSE [source=prediction]", "LOCALIZATION_POSE [source=candidate]", "PATH_TICK"];
pub const NAMES: [&str;5] = ["Estimate","Odometry","Prediction","Candidate","Path tick"];
fn field_latest<'a>(s:&'a Session,stream:&str,t:f64,registration:&Row)->Option<&'a Row>{
    let indices=s.streams.get(stream)?;
    let end=indices.partition_point(|&i|s.rows[i].time.is_some_and(|v|v<=t));
    let next=s.streams.get("LOCALIZATION_REGISTER").and_then(|rows|rows.iter().map(|&i|&s.rows[i]).find(|r|r.line>registration.line)).map_or(usize::MAX,|r|r.line);
    indices[..end].iter().rev().map(|&i|&s.rows[i])
        .find(|row|row.line>registration.line && row.line<next && row.time.is_some_and(|v|v>=registration.time.unwrap_or(0.0)))
}
pub fn estimate_at(s: &Session,t:f64) -> Option<Pose> {
    let reg=s.latest("LOCALIZATION_REGISTER",t)?;
    field_latest(s,POSES[0],t,reg).and_then(|r|Pose::read(r,""))
        .or_else(||field_latest(s,"MOTION_STEP",t,reg).and_then(|r|Pose::read(r,"")))
        .or_else(||field_latest(s,"PATH_TICK",t,reg).and_then(|r|Pose::read(r,"")))
        .or_else(||Pose::read(reg,"start_"))
}
pub fn range_color(index:&str)->Color {
    match index {"0"=>RED,"1"=>LIME,"2"=>SKYBLUE,"3"=>YELLOW,_=>MAGENTA}
}
fn field(cfg: &Config, w:f32,l:f32) {
    for i in 0..6 { for j in 0..6 {
        let x = (i as f32+0.5)*w/6.0-w/2.0;
        let y = (j as f32+0.5)*l/6.0-l/2.0;
        let v = if (i+j)%2==0 {0.27} else {0.29};
        draw_cube(ground(x,y,-0.022),vec3(w/6.0-0.004,0.04,l/6.0-0.004),None,Color::new(v,v,v+0.02,1.0));
    }}
    for side in [-1.0,1.0] {
        draw_cube(ground(side*w/2.0,0.0,0.10),vec3(0.035,0.20,l),None,DARKGRAY);
        draw_cube(ground(0.0,side*l/2.0,0.10),vec3(w,0.20,0.035),None,DARKGRAY);
    }
    line(ground(-w/2.0,0.0,0.004),ground(w/2.0,0.0,0.004),WHITE);
    line(ground(0.0,-l/2.0,0.004),ground(0.0,l/2.0,0.004),WHITE);
    if cfg.override_goals {
        // Nominal fixed housings from the existing Ozton Appendix A preset.
        let goals = [(-0.5981,1.1961,0.1465,DARKGRAY),(0.5981,1.1961,0.0825,BLUE),
            (-1.1961,0.5981,0.1465,DARKGRAY),(1.1961,0.5981,0.0825,BLUE),
            (0.0,0.0,0.2227,DARKGRAY),(-1.1961,-0.5981,0.0825,RED),
            (1.1961,-0.5981,0.1465,DARKGRAY),(-0.5981,-1.1961,0.0825,RED),
            (0.5981,-1.1961,0.1465,DARKGRAY)];
        for (x,y,h,c) in goals {
            draw_cube(ground(x,y,h/2.0),vec3(0.1425,h,0.1425),None,c);
            draw_cube_wires(ground(x,y,h/2.0),vec3(0.1425,h,0.1425),BLACK);
        }
        for side in [-1.0,1.0] { for along in [-1.0,1.0] {
            draw_cube(ground(side*(1.7832-0.0475),along*(1.7832-0.2906),0.29175),
                vec3(0.095,0.5835,0.107),None,GRAY);
        }}
    }
    for o in &cfg.obstacles {
        draw_cube(ground(o.x_m,o.y_m,o.height_m/2.0),vec3(o.width_m,o.height_m,o.length_m),None,BROWN);
    }
}
fn outline(p:Pose,cfg:&Config,h:f32,c:Color) {
    let a=cfg.robot_width_m/2.0; let b=cfg.robot_length_m/2.0;
    let corners = [(-a,-b),(a,-b),(a,b),(-a,b)];
    for i in 0..4 {
        let (x,y)=corners[i]; let (u,v)=corners[(i+1)%4];
        line(p.at(x,y,h,cfg),p.at(u,v,h,cfg),c);

    }
    line(p.at(0.0,0.0,h,cfg),p.at(0.0,b+0.12,h,cfg),c);
    line(p.at(0.0,b+0.12,h,cfg),p.at(-0.06,b+0.03,h,cfg),c);
    line(p.at(0.0,b+0.12,h,cfg),p.at(0.06,b+0.03,h,cfg),c);
}
fn chassis(p:Pose,cfg:&Config) {
    let a=cfg.robot_width_m/2.0;
    let b=cfg.robot_length_m/2.0;
    let h=cfg.robot_height_m;
    let corners=[(-a,-b),(a,-b),(a,b),(-a,b)];
    let mut vertices=Vec::with_capacity(24);
    let mut indices=Vec::with_capacity(36);
    let point=|i:usize| {let (x,y)=corners[i%4];p.at(x,y,if i<4 {0.0}else{h},cfg)};
    let faces=[([0,1,2,3],Color::new(0.13,0.26,0.36,1.0)),
        ([4,7,6,5],Color::new(0.36,0.72,0.93,1.0)),
        ([0,4,5,1],Color::new(0.20,0.43,0.60,1.0)),
        ([1,5,6,2],Color::new(0.25,0.52,0.73,1.0)),
        ([2,6,7,3],Color::new(0.30,0.62,0.83,1.0)),
        ([3,7,4,0],Color::new(0.18,0.39,0.55,1.0))];
    for (face,color) in faces {
        let i=vertices.len() as u16;
        for v in face {vertices.push(Vertex::new2(point(v),Vec2::ZERO,color));}
        indices.extend_from_slice(&[i,i+1,i+2,i,i+2,i+3]);
    }
    draw_mesh(&Mesh{vertices,indices,texture:None});
    for i in 0..4 {line(point(i),point(i+4),WHITE);}
    outline(p,cfg,h+0.001,WHITE);
}
fn ellipse(p:Pose,xx:f64,xy:f64,yy:f64) {
    if xx<0.0 || yy<0.0 || xx*yy<xy*xy {return;}
    let a = 0.5*(2.0*xy).atan2(xx-yy);
    let d = ((xx-yy).powi(2)+4.0*xy*xy).sqrt();
    let r1 = 2.0*((xx+yy+d)/2.0).max(0.0).sqrt();
    let r2 = 2.0*((xx+yy-d)/2.0).max(0.0).sqrt();
    let point = |i:i32| {
        let t=i as f64*std::f64::consts::TAU/64.0;
        ground(p.x+(r1*t.cos()*a.cos()-r2*t.sin()*a.sin()) as f32,
            p.y+(r1*t.cos()*a.sin()+r2*t.sin()*a.cos()) as f32,0.016)
    };
    for i in 0..64 {line(point(i),point(i+1),MAGENTA);}
}
pub fn draw(s:&Session,cfg:&Config,t:f64,layers:&[bool;5],future:bool,ranges:bool,assets:Option<&crate::models::Assets>,layout:FieldLayout) {
    let reg=s.latest("LOCALIZATION_REGISTER",t);
    let w=reg.and_then(|r|r.num("width_m")).filter(|x|*x>0.0).map_or(cfg.width_m,|x|x as f32);
    let l=reg.and_then(|r|r.num("length_m")).filter(|x|*x>0.0).map_or(cfg.length_m,|x|x as f32);
    if let Some(assets)=assets {
        draw_cube(ground(0.0,0.0,-0.026),vec3(w,0.049,l),None,Color::new(0.20,0.22,0.24,1.0));
        assets.draw_field(layout);
        for o in &cfg.obstacles {draw_cube(ground(o.x_m,o.y_m,o.height_m/2.0),vec3(o.width_m,o.height_m,o.length_m),None,BROWN);}
    } else {field(cfg,w,l);}
    // An unregistered pose is local odometry, not a position on the field.
    let Some(reg)=reg else {return;};
    let registered_time=reg.time.unwrap_or(0.0);
    let next_registration=s.streams.get("LOCALIZATION_REGISTER").and_then(|indices|indices.iter().map(|&i|&s.rows[i]).find(|r|r.line>reg.line)).map_or(usize::MAX,|r|r.line);
    for (i,k) in POSES.iter().enumerate() {
        if !layers[i] {continue;}
        if let Some(indices)=s.streams.get(*k) {
            let mut prior:Option<(f64,Pose)>=None;
            for &index in indices {
                let row=&s.rows[index];
                let Some(time)=row.time else {continue};
                if !future && time>t {break;}
                if row.line<=reg.line || row.line>=next_registration || time<registered_time {continue;}
                if let Some(p)=Pose::read(row,"") {
                    if let Some((pt,q))=prior {
                        if time-pt<0.5 {
                            let mut c=path_color(i); if time>t {c.a=0.25;}
                            line(ground(q.x,q.y,0.01+i as f32*0.003),ground(p.x,p.y,0.01+i as f32*0.003),c);
                        }
                    }
                    prior=Some((time,p));
                }
            }
        }
        if i!=0 {
            if let Some(p)=field_latest(s,k,t,reg).filter(|r|r.time.is_some_and(|v|t-v<0.5)).and_then(|r|Pose::read(r,"")) {
                outline(p,cfg,0.025+i as f32*0.005,path_color(i));
            }
        }
    }
    let start=Pose::read(reg,"start_");
    if let Some(p)=start {outline(p,cfg,0.03,GREEN); draw_sphere(ground(p.x,p.y,0.03),0.03,None,GREEN);}
    if let Some(p)=estimate_at(s,t) {
        chassis(p,cfg);
        outline(p,cfg,0.008,WHITE);
        if let Some(r)=field_latest(s,"VELOCITY_UNCERTAINTY",t,reg).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(xx),Some(xy),Some(yy))=(r.num("cov_xx_m2"),r.num("cov_xy_m2"),r.num("cov_yy_m2")) {
                ellipse(p,xx,xy,yy);
            }
        }
        if let Some(r)=field_latest(s,"LOCALIZATION",t,reg).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(f),Some(v))=(r.num("forward_mps"),r.num("lateral_mps")) {
                line(p.at(0.0,0.0,0.045,cfg),p.at(v as f32*0.25,f as f32*0.25,0.045,cfg),YELLOW);
            }
        }
        if ranges {for (k,m) in &cfg.sensors {
            let stream=format!("LOCALIZATION_RANGE [index={k}]");
            let Some(r)=field_latest(s,&stream,t,reg) else {continue};
            let Some(acquisition)=r.num("sample_ms").map(|ms|s.sample_time(ms))
                .filter(|v|*v>=registered_time && *v<=t && t-*v<=cfg.range_max_age_s) else {continue};
            let Some(sensor_pose)=estimate_at(s,acquisition) else {continue};
            let bearing=m.bearing_deg.to_radians();
            let origin=sensor_pose.at(m.right_m,m.forward_m,m.height_m,cfg);
            // Raw measured range only. No raycast, prediction, clipping or snapped endpoints.
            if let Some(d)=r.num("distance_m").filter(|d|*d>0.0) {
                let endpoint=sensor_pose.at(m.right_m-bearing.sin()*d as f32,
                    m.forward_m+bearing.cos()*d as f32,m.height_m,cfg);
                let c=range_color(k);
                let axis=(endpoint-origin).normalize_or_zero();
                let side=axis.cross(Vec3::Y).normalize_or_zero()*0.0015;
                for offset in [Vec3::ZERO,side,-side,Vec3::Y*0.0015,-Vec3::Y*0.0015] {
                    line(origin+offset,endpoint+offset,c);
                }
                draw_sphere(endpoint,0.009,None,c);
            }
        }}
        if let Some(r)=field_latest(s,"MCL",t,reg).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(x),Some(y))=(r.num("candidate_x_m"),r.num("candidate_y_m")) {
                line(ground(p.x,p.y,0.035),ground(x as f32,y as f32,0.035),MAGENTA);
                draw_sphere(ground(x as f32,y as f32,0.035),0.025,None,MAGENTA);
            }
        }
    }
}
