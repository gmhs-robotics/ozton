use crate::log::{Row, Session};
use macroquad::prelude::*;
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Clone, Deserialize)]
#[serde(default)]
pub struct Config {
    pub width_m: f32, pub length_m: f32,
    pub robot_width_m: f32, pub robot_length_m: f32, pub robot_height_m: f32,
    pub clockwise_heading: bool, pub override_goals: bool,
    pub sensors: BTreeMap<String, Mount>, pub obstacles: Vec<Obstacle>,
    pub asset_dir: Option<String>, pub initial_objects: bool,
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
            asset_dir: None, initial_objects: false }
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
pub fn estimate_at(s: &Session,t:f64) -> Option<Pose> {
    s.latest(POSES[0],t).and_then(|r|Pose::read(r,""))
        .or_else(||s.rows.iter().rev().find(|r|r.kind=="MOTION_STEP" && r.time.is_some_and(|v|v<=t)).and_then(|r|Pose::read(r,"")))
        .or_else(|| s.latest("PATH_TICK",t).and_then(|r|Pose::read(r,"")))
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
        let goals = [(-0.5981,1.1961,0.1465,YELLOW),(0.5981,1.1961,0.0825,BLUE),
            (-1.1961,0.5981,0.1465,YELLOW),(1.1961,0.5981,0.0825,BLUE),
            (0.0,0.0,0.2227,YELLOW),(-1.1961,-0.5981,0.0825,RED),
            (1.1961,-0.5981,0.1465,YELLOW),(-0.5981,-1.1961,0.0825,RED),
            (0.5981,-1.1961,0.1465,YELLOW)];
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
pub fn draw(s:&Session,cfg:&Config,t:f64,layers:&[bool;5],future:bool,ranges:bool,assets:Option<&crate::models::Assets>) {
    let reg=s.latest("LOCALIZATION_REGISTER",t);
    let w=reg.and_then(|r|r.num("width_m")).filter(|x|*x>0.0).map_or(cfg.width_m,|x|x as f32);
    let l=reg.and_then(|r|r.num("length_m")).filter(|x|*x>0.0).map_or(cfg.length_m,|x|x as f32);
    if let Some(assets)=assets {
        assets.draw_field();
        for o in &cfg.obstacles {draw_cube(ground(o.x_m,o.y_m,o.height_m/2.0),vec3(o.width_m,o.height_m,o.length_m),None,BROWN);}
    } else {field(cfg,w,l);}
    for (i,k) in POSES.iter().enumerate() {
        if !layers[i] {continue;}
        if let Some(indices)=s.streams.get(*k) {
            let mut prior:Option<(f64,Pose)>=None;
            for &index in indices {
                let row=&s.rows[index];
                let Some(time)=row.time else {continue};
                if !future && time>t {break;}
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
            if let Some(p)=s.latest(k,t).filter(|r|r.time.is_some_and(|v|t-v<0.5)).and_then(|r|Pose::read(r,"")) {
                outline(p,cfg,0.025+i as f32*0.005,path_color(i));
            }
        }
    }
    let start=reg.and_then(|r|Pose::read(r,"start_"))
        .or_else(|| s.streams.get(POSES[0]).and_then(|v|v.first()).and_then(|&i|Pose::read(&s.rows[i],"")));
    if let Some(p)=start {outline(p,cfg,0.03,GREEN); draw_sphere(ground(p.x,p.y,0.03),0.03,None,GREEN);}
    if let Some(p)=estimate_at(s,t) {
        chassis(p,cfg);
        outline(p,cfg,0.008,WHITE);
        if let Some(r)=s.latest("VELOCITY_UNCERTAINTY",t).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(xx),Some(xy),Some(yy))=(r.num("cov_xx_m2"),r.num("cov_xy_m2"),r.num("cov_yy_m2")) {
                ellipse(p,xx,xy,yy);
            }
        }
        if let Some(r)=s.latest("LOCALIZATION",t).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(f),Some(v))=(r.num("forward_mps"),r.num("lateral_mps")) {
                line(p.at(0.0,0.0,0.045,cfg),p.at(v as f32*0.25,f as f32*0.25,0.045,cfg),YELLOW);
            }
        }
        if ranges {for (k,m) in &cfg.sensors {
            let stream=format!("LOCALIZATION_RANGE [index={k}]");
            let Some(r)=s.latest(&stream,t) else {continue};
            if !r.time.is_some_and(|v|t-v<0.5) {continue;}
            let acquisition=r.num("sample_ms").map(|ms|(ms-s.origin)/1000.0)
                .filter(|v|*v>=0.0 && *v<=t);
            let Some(sensor_pose)=acquisition.and_then(|v|estimate_at(s,v)) else {continue};
            let bearing=m.bearing_deg.to_radians();
            let origin=sensor_pose.at(m.right_m,m.forward_m,m.height_m,cfg);
            let end=|d:f64,h:f32| sensor_pose.at(m.right_m+bearing.sin()*d as f32,
                m.forward_m+bearing.cos()*d as f32,h,cfg);
            if let Some(d)=r.num("calibrated_m").or_else(||r.num("distance_m")).filter(|d|*d>=0.0) {
                let c=if r.text("occluded")=="true" {GRAY} else if r.text("status")=="accepted" {LIME} else {RED};
                let endpoint=end(d,m.height_m);
                line(origin,endpoint,c); draw_sphere(endpoint,0.015,None,c);
                line(sensor_pose.at(m.right_m,m.forward_m,0.007,cfg),end(d,0.007),c);
            }
            if let Some(d)=r.num("predicted_m").filter(|d|*d>=0.0) {
                draw_sphere(end(d,m.height_m),0.018,None,ORANGE);
            }
        }}
        if let Some(r)=s.latest("MCL",t).filter(|r|r.time.is_some_and(|v|t-v<0.5)) {
            if let (Some(x),Some(y))=(r.num("candidate_x_m"),r.num("candidate_y_m")) {
                line(ground(p.x,p.y,0.035),ground(x as f32,y as f32,0.035),MAGENTA);
                draw_sphere(ground(x as f32,y as f32,0.035),0.025,None,MAGENTA);
            }
        }
    }
}
