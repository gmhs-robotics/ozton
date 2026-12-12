//! Editable differential-drive route geometry and Ozton host-build export.
//! Coordinates are metres, +X right, +Y forward, heading CCW from +Y.
//! This module is shared by the desktop editor, CLI and MCP. It has no GPU dependencies.
use serde::{Serialize,Deserialize};
use std::{fs, ops::{Add, Mul, Sub}, path::Path};
#[derive(Clone,Copy,Debug,Default,Serialize,Deserialize,PartialEq)]
pub struct Point{pub x:f64,pub y:f64}
impl Add for Point {
    type Output = Self;
    fn add(self, b: Self) -> Self { Self::new(self.x + b.x, self.y + b.y) }
}
impl Sub for Point {
    type Output = Self;
    fn sub(self, b: Self) -> Self { Self::new(self.x - b.x, self.y - b.y) }
}
impl Mul<f64> for Point {
    type Output = Self;
    fn mul(self, k: f64) -> Self { Self::new(self.x * k, self.y * k) }
}
impl Point{
    pub fn new(x:f64,y:f64)->Self{Self{x,y}}
    pub fn distance(self,b:Self)->f64{(self.x-b.x).hypot(self.y-b.y)}
    pub fn lerp(self,b:Self,t:f64)->Self{self+(b-self)*t}
    fn finite(self)->bool{self.x.is_finite()&&self.y.is_finite()}
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub enum Segment{Line{end:Point},Cubic{control1:Point,control2:Point,end:Point}}
impl Segment{
    pub fn end(self)->Point{match self{Self::Line{end}|Self::Cubic{end,..}=>end}}
    pub fn set_end(&mut self,p:Point){match self{Self::Line{end}=>*end=p,Self::Cubic{control2,end,..}=>{*control2=*control2+(p-*end);*end=p;}}}
    pub fn controls(self)->Vec<Point>{match self{Self::Line{end}=>vec![end],Self::Cubic{control1,control2,end}=>vec![control1,control2,end]}}
    pub fn eval(self,start:Point,t:f64)->Point{match self{
        Self::Line{end}=>if t==1.0{end}else{start.lerp(end,t)},
        Self::Cubic{control1:b,control2:c,end:d}=>{let u=1.0-t;start*(u*u*u)+b*(3.0*u*u*t)+c*(3.0*u*t*t)+d*(t*t*t)}
    }}
    fn control_length(self,start:Point)->f64{match self{Self::Line{end}=>start.distance(end),Self::Cubic{control1,control2,end}=>start.distance(control1)+control1.distance(control2)+control2.distance(end)}}
}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
pub struct Route{
    pub name:String,pub start:Point,pub segments:Vec<Segment>,
    #[serde(default="spacing")]pub spacing_m:f64,
}
fn spacing()->f64{0.025}
impl Default for Route{fn default()->Self{Self{name:"Path 1".into(),start:Point::default(),segments:vec![],spacing_m:spacing()}}}
impl Route{
    pub fn start_of(&self,i:usize)->Point{if i==0{self.start}else{self.segments[i-1].end()}}
    pub fn append(&mut self,end:Point,cubic:bool){
        let a=self.segments.last().map_or(self.start,|s|s.end());
        self.segments.push(if cubic{Segment::Cubic{control1:a.lerp(end,1.0/3.0),control2:a.lerp(end,2.0/3.0),end}}else{Segment::Line{end}});
    }
    pub fn set_start(&mut self,p:Point){
        if let Some(Segment::Cubic{control1,..})=self.segments.first_mut(){*control1=*control1+(p-self.start);}self.start=p;
    }
    pub fn set_end(&mut self,i:usize,p:Point){let old=self.segments[i].end();self.segments[i].set_end(p);if let Some(Segment::Cubic{control1,..})=self.segments.get_mut(i+1){*control1=*control1+(p-old);}}
    pub fn toggle(&mut self,i:usize){let a=self.start_of(i);let end=self.segments[i].end();self.segments[i]=match self.segments[i]{Segment::Line{..}=>Segment::Cubic{control1:a.lerp(end,1.0/3.0),control2:a.lerp(end,2.0/3.0),end},_=>Segment::Line{end}};}
    pub fn split(&mut self,i:usize,t:f64){
        let a=self.start_of(i);
        let (first,second)=match self.segments[i]{
            Segment::Line{end}=>{let mid=a.lerp(end,t);(Segment::Line{end:mid},Segment::Line{end})}
            Segment::Cubic{control1:b,control2:c,end:d}=>{let ab=a.lerp(b,t);let bc=b.lerp(c,t);let cd=c.lerp(d,t);let abc=ab.lerp(bc,t);let bcd=bc.lerp(cd,t);let mid=abc.lerp(bcd,t);
                (Segment::Cubic{control1:ab,control2:abc,end:mid},Segment::Cubic{control1:bcd,control2:cd,end:d})}
        };self.segments.splice(i..=i,[first,second]);
    }
    pub fn samples(&self)->Result<Vec<Point>,String>{
        if !self.start.finite()||!self.spacing_m.is_finite()||self.spacing_m<=0.0{return Err("Invalid start or point spacing".into());}
        if self.segments.is_empty(){return Err("Add at least one segment".into());}
        let mut pts=vec![self.start];
        for(i,s)in self.segments.iter().enumerate(){
            let a=self.start_of(i);let l=s.control_length(a);
            if !l.is_finite()||l<=1e-9||s.controls().iter().any(|p|!p.finite()){return Err(format!("Invalid segment {}",i+1));}
            let count=(l/self.spacing_m).ceil()as usize;
            if count>4096-pts.len(){return Err("Ozton supports at most 4096 path samples; increase spacing".into());}
            for j in 1..=count{
                let p=s.eval(a,j as f64/count as f64);
                if p.distance(*pts.last().unwrap())<1e-6{return Err(format!("Degenerate sample in segment {}",i+1));}
                pts.push(p);
            }
        }
        Ok(pts)
    }
}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
pub struct Plan{pub schema_version:u32,pub routes:Vec<Route>}
impl Default for Plan{fn default()->Self{Self{schema_version:1,routes:vec![Route::default()]}}}
impl Plan{
    pub fn load(path:&Path)->Result<Self,String>{
        let plan:Self=serde_json::from_reader(fs::File::open(path).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
        if plan.schema_version!=1||plan.routes.is_empty()||plan.routes.len()>100{return Err("Invalid plan schema or route count (1..100)".into());}
        for r in &plan.routes{if r.name.trim().is_empty()||!r.start.finite()||!r.spacing_m.is_finite()||r.spacing_m<=0.0||r.segments.len()>4095||r.segments.iter().flat_map(|s|s.controls()).any(|p|!p.finite()){return Err("Invalid route geometry".into());}}
        Ok(plan)
    }
    pub fn report(&self,cfg:&crate::project::Config)->serde_json::Value{
        let routes:Vec<_>=self.routes.iter().map(|r|match r.samples(){
            Ok(pts)=>{
                let length=pts.windows(2).map(|p|p[0].distance(p[1])).sum::<f64>();
                let out=pts.iter().filter(|p|p.x.abs()>cfg.width_m as f64/2.0||p.y.abs()>cfg.length_m as f64/2.0).count();
                let sharp=pts.windows(3).filter(|p|{let a=p[1]-p[0];let b=p[2]-p[1];a.x*b.x+a.y*b.y<0.0}).count();
                serde_json::json!({"name":r.name,"samples":pts.len(),"length_m":length,"out_of_field_center_samples":out,"sharp_reversals":sharp})
            }
            Err(e)=>serde_json::json!({"name":r.name,"error":e})
        }).collect();
        serde_json::json!({"routes":routes,"note":"Geometry preview only; center bounds are not swept-footprint collision validation. Ozton parameterizes speed at firmware build time."})
    }
    /// Generate a host-side module compatible with the public Ozton PathBuilder.
    /// Actual physical limits are passed by the application build script, not fabricated by the editor.
    pub fn rust(&self)->Result<String,String>{
        use std::fmt::Write;
        if self.schema_version!=1||self.routes.is_empty(){return Err("Invalid plan schema or no routes".into());}
        let mut out=String::from("// Generated by Ozton Robot Hub. Host-side only (build.rs).\nuse ozton_math::{geometry::DVec2, path::{PathBuilder, Path, Limits, PathError}, qty};\n\n");
        let point=|p:Point|format!("DVec2::new({:?}, {:?})",p.x,p.y);
        for(i,r)in self.routes.iter().enumerate(){
            r.samples().map_err(|e|format!("{}: {e}",r.name))?;
            writeln!(out,"/// Route {}\npub fn path_{}(limits: Limits) -> Result<Path, PathError> {{",i+1,i+1).unwrap();
            writeln!(out,"    PathBuilder::new({}, qty!(({:?}) m))",point(r.start),r.spacing_m).unwrap();
            for s in &r.segments{match *s{
                Segment::Line{end}=>writeln!(out,"        .line_to({})",point(end)).unwrap(),
                Segment::Cubic{control1,control2,end}=>writeln!(out,"        .cubic_to({}, {}, {})",point(control1),point(control2),point(end)).unwrap()
            }}
            out.push_str("        .build(limits)\n}\n\n");
        }
        out.push_str(r#"/// Emit the prepared samples and the exact physical limits used to generate them.
pub fn write_path(out: &mut impl std::io::Write, name: &str, path: &Path) -> std::io::Result<()> {
    writeln!(out, "pub static {name}: &[ozton::math::path::PathSample] = &[")?;
    for s in path.samples() {
        writeln!(out, "ozton::math::path::PathSample {{ pose: ozton::math::geometry::Pose::new(ozton::math::geometry::DVec2::new({:?}, {:?}), ozton::qty!((f64::from_bits({:#x})) rad)), curvature: {:?}, distance: {:?}, speed: {:?}, speed_cap: {:?}, time: {:?} }},",
            s.pose.position.x, s.pose.position.y, s.pose.heading.value.to_bits(), s.curvature, s.distance, s.speed, s.speed_cap, s.time)?;
    }
    writeln!(out, "];")?;
    writeln!(out, "pub const {name}_LIMITS: [f64; 7] = {:?};", path.limits().as_array())
}
"#);
        Ok(out)
    }
}


/// Exact build-time path profile. Samples are [x, y, heading, curvature,
/// distance, speed, speed_cap, time], in SI units. This is read-only evidence.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PreparedPath {
    pub name: String,
    pub samples: Vec<[f64; 8]>,
}

impl PreparedPath {
    pub fn validate(&self) -> Result<(), String> {
        if self.name.is_empty() || !self.name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
            || self.samples.len() < 2 || self.samples.len() > 4096
            || self.samples.iter().flatten().any(|v| !v.is_finite())
            || self.samples.windows(2).any(|pair| pair[1][4] < pair[0][4] || pair[1][7] < pair[0][7])
        {
            return Err(format!("Invalid generated path profile {}", self.name));
        }
        Ok(())
    }

    pub fn read_directory(dir: &Path) -> Result<Vec<Self>, String> {
        if !dir.exists() { return Ok(Vec::new()); }
        let mut paths = Vec::new();
        for entry in fs::read_dir(dir).map_err(|e| e.to_string())? {
            let entry = entry.map_err(|e| e.to_string())?;
            let name = entry.file_name();
            let name = name.to_string_lossy();
            if !name.starts_with("ozton-path-") || !name.ends_with(".json") || !entry.file_type().map_err(|e| e.to_string())?.is_file() { continue; }
            if entry.metadata().map_err(|e| e.to_string())?.len() > 2_000_000 {
                return Err(format!("Generated path profile exceeds size limit: {name}"));
            }
            let path: Self = serde_json::from_reader(fs::File::open(entry.path()).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
            path.validate()?;
            if name != format!("ozton-path-{}.json", path.name) {
                return Err("Generated path filename and name disagree".into());
            }
            paths.push(path);
        }
        paths.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(paths)
    }
}

#[cfg(test)]
mod prepared_tests {
    use super::*;

    #[test]
    fn preserves_exact_profile_and_rejects_nonmonotonic_distance() {
        let dir = tempfile::tempdir().unwrap();
        let mut profile = PreparedPath { name: "MATCH_OPENING_CURVE".into(), samples: vec![[0.0; 8], [1.0, 0.0, 0.0, 0.0, 1.0, 0.5, 1.0, 2.0]] };
        serde_json::to_writer(fs::File::create(dir.path().join("ozton-path-MATCH_OPENING_CURVE.json")).unwrap(), &profile).unwrap();
        let loaded = PreparedPath::read_directory(dir.path()).unwrap();
        assert_eq!(loaded[0].samples, profile.samples);
        profile.samples[1][4] = -1.0;
        assert!(profile.validate().is_err());
    }
}
