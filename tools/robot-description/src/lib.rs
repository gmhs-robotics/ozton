//! Serde robot hardware description, independent of GUI, firmware and file format.
use serde::{Deserialize,Serialize};
use std::{collections::{BTreeMap,BTreeSet},fmt::Write as _,path::{Path,PathBuf},fs};
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub enum Length { M(f64), Mm(f64), Cm(f64), In(f64), Ft(f64) }
impl Length {
    pub fn metres(self)->f64{match self{Self::M(v)=>v,Self::Mm(v)=>v*0.001,Self::Cm(v)=>v*0.01,Self::In(v)=>v*0.0254,Self::Ft(v)=>v*0.3048}}
    fn rust(self)->String{let (v,u)=match self{Self::M(v)=>(v,"m"),Self::Mm(v)=>(v,"mm"),Self::Cm(v)=>(v,"cm"),Self::In(v)=>(v,"in"),Self::Ft(v)=>(v,"ft")};format!("qty!(({v:?}) {u})")}
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub enum Angle { Deg(f64), Rad(f64) }
impl Angle{
    pub fn degrees(self)->f64{match self{Self::Deg(v)=>v,Self::Rad(v)=>v.to_degrees()}}
    fn rust(self)->String{let(v,u)=match self{Self::Deg(v)=>(v,"deg"),Self::Rad(v)=>(v,"rad")};format!("qty!(({v:?}) {u})")}
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Mount{pub right:Length,pub forward:Length,pub up:Length,pub yaw:Angle}
impl Mount{
    pub fn xyz(self)->[f64;3]{[self.right.metres(),self.forward.metres(),self.up.metres()]}
    fn valid(self)->bool{self.xyz().iter().all(|v|v.is_finite())&&self.yaw.degrees().is_finite()}
}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq)]
pub enum Direction{Forward,Reverse}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq)]
pub enum MotorKind{Red,Green,Blue,Exp}
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq)]
pub enum DeviceKind{Radio,Motor(MotorKind,Direction),Rotation(Direction),Inertial,Distance}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Device{pub name:String,pub label:String,pub port:u8,pub kind:DeviceKind,#[serde(default)]pub mount:Option<Mount>}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DriveMotor{pub device:String,pub gearing:Vec<(u16,u16)>}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Differential{pub track_width:Length,pub wheel_diameter:Length,pub left:Vec<DriveMotor>,pub right:Vec<DriveMotor>,pub motor_balance:bool}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Wheel{pub device:String,pub diameter:Length,pub gearing:Option<f64>}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Tracking{pub drive_encoders:bool,pub wheels:Vec<Wheel>,pub imu:Option<String>,pub planar_acceleration:bool,pub ranges:Vec<String>}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Geometry{pub left:Length,pub right:Length,pub rear:Length,pub front:Length,pub height:Option<Length>,pub tracking_origin:[Length;3]}
impl Geometry{
    pub fn size(&self)->[f64;2]{[self.left.metres()+self.right.metres(),self.rear.metres()+self.front.metres()]}
    pub fn center(&self)->[f64;2]{[(self.right.metres()-self.left.metres())/2.0-self.tracking_origin[0].metres(),(self.front.metres()-self.rear.metres())/2.0-self.tracking_origin[1].metres()]}
}
/// Extensible typed constants for handwritten controller builders. No arbitrary Rust expressions.
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq)]
pub enum Setting{Scalar(f64),Flag(bool),Count(u32),Millis(u64),Length(Length),Angle(Angle),Mps(f64),Mps2(f64),Radps(f64),Radps2(f64)}
impl Setting{
    fn rust(self)->Result<(String,String),String>{
        let q=|ty:&str,x:f64,unit:&str|->Result<(String,String),String>{if !x.is_finite(){return Err("Non-finite quantity".into());}Ok((format!("ozton_math::uom::si::f64::{ty}"),format!("qty!(({x:?}) {unit})")))};
        Ok(match self{
            Self::Scalar(x)=>{if !x.is_finite(){return Err("Non-finite scalar".into());}("f64".into(),format!("{x:?}"))},
            Self::Flag(x)=>("bool".into(),x.to_string()),Self::Count(x)=>("usize".into(),x.to_string()),
            Self::Millis(x)=>("std::time::Duration".into(),format!("std::time::Duration::from_millis({x})")),
            Self::Length(x)=>{if !x.metres().is_finite(){return Err("Non-finite length".into());}("Length".into(),x.rust())},
            Self::Angle(x)=>{if !x.degrees().is_finite(){return Err("Non-finite angle".into());}("Angle".into(),x.rust())},
            Self::Mps(x)=>q("Velocity",x,"m/s")?,Self::Mps2(x)=>q("Acceleration",x,"m/s^2")?,
            Self::Radps(x)=>q("AngularVelocity",x,"rad/s")?,Self::Radps2(x)=>q("AngularAcceleration",x,"rad/s^2")?,
        })
    }
}
#[derive(Clone,Debug,Serialize,Deserialize,PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Robot{
    pub schema_version:u32,pub name:String,pub geometry:Geometry,pub devices:Vec<Device>,pub differential:Differential,pub tracking:Tracking,
    #[serde(default)]pub settings:BTreeMap<String,Setting>,
}
fn ident(s:&str)->bool{
    let mut c=s.bytes();c.next().is_some_and(|v|v.is_ascii_alphabetic()||v==b'_')&&c.all(|v|v.is_ascii_alphanumeric()||v==b'_')&&s!="_"
}
fn positive(v:f64)->bool{v.is_finite()&&v>0.0}
impl Robot{
    /// Incomplete draft for a new survey; validation prevents generation until measured.
    pub fn draft(name:String)->Self{
        let zero=Length::Mm(0.0);
        Self{schema_version:1,name,geometry:Geometry{left:zero,right:zero,rear:zero,front:zero,height:None,tracking_origin:[zero;3]},devices:vec![],differential:Differential{track_width:zero,wheel_diameter:zero,left:vec![],right:vec![],motor_balance:false},tracking:Tracking{drive_encoders:false,wheels:vec![],imu:None,planar_acceleration:false,ranges:vec![]},settings:BTreeMap::new()}
    }
    pub fn parse(source:&str)->Result<Self,String>{let r:Self=ron::from_str(source).map_err(|e|e.to_string())?;r.validate()?;Ok(r)}
    pub fn read(path:&Path)->Result<Self,String>{Self::parse(&fs::read_to_string(path).map_err(|e|e.to_string())?)}
    pub fn pretty(&self)->Result<String,String>{self.validate()?;ron::ser::to_string_pretty(self,ron::ser::PrettyConfig::default()).map_err(|e|e.to_string())}
    pub fn device(&self,name:&str)->Result<&Device,String>{self.devices.iter().find(|d|d.name==name).ok_or_else(||format!("Unknown device {name}"))}
    pub fn validate(&self)->Result<(),String>{
        if self.schema_version!=1||self.name.trim().is_empty(){return Err("Expected schema_version 1 and nonempty name".into());}
        let g=&self.geometry;
        if ![g.left,g.right,g.rear,g.front].iter().all(|v|v.metres().is_finite()&&v.metres()>=0.0)||!g.size().iter().all(|v|positive(*v))||!g.tracking_origin.iter().all(|v|v.metres().is_finite())||g.tracking_origin[2].metres()!=0.0||g.height.is_some_and(|v|!positive(v.metres())){return Err("Invalid geometry; tracking origin must be on the floor".into());}
        let mut ports=BTreeSet::new();let mut names=BTreeSet::new();let mut upper=BTreeSet::new();
        for d in &self.devices{
            if !ident(&d.name)||d.label.is_empty()||!names.insert(&d.name)||!upper.insert(d.name.to_ascii_uppercase())||!(1..=21).contains(&d.port)||!ports.insert(d.port){return Err(format!("Invalid/duplicate device name or port: {}",d.name));}
            if d.mount.is_some_and(|m|!m.valid()||m.up.metres()<0.0){return Err(format!("Invalid mount: {}",d.name));}
        }
        let d=&self.differential;
        if !positive(d.track_width.metres())||!positive(d.wheel_diameter.metres())||d.left.is_empty()||d.right.is_empty(){return Err("Invalid differential drive".into());}
        let mut used=BTreeSet::new();
        for m in d.left.iter().chain(&d.right){
            if !used.insert(&m.device)||!matches!(self.device(&m.device)?.kind,DeviceKind::Motor(..))||m.gearing.is_empty()||m.gearing.iter().any(|&(a,b)|a==0||b==0){return Err(format!("Invalid drive motor {}",m.device));}
        }
        let mut sources=BTreeSet::new();
        for w in &self.tracking.wheels{
            let d=self.device(&w.device)?;
            if !sources.insert(&w.device)||!matches!(d.kind,DeviceKind::Rotation(_))||d.mount.is_none()||!positive(w.diameter.metres())||w.gearing.is_some_and(|v|!positive(v)){return Err(format!("Invalid tracking wheel {}",w.device));}
        }
        if let Some(imu)=&self.tracking.imu{let d=self.device(imu)?;if d.kind!=DeviceKind::Inertial||d.mount.is_none()||!sources.insert(imu){return Err("Invalid tracking IMU".into());}}
        if self.tracking.ranges.len()>8{return Err("Too many range sources (maximum 8)".into());}
        for range in &self.tracking.ranges{let d=self.device(range)?;if d.kind!=DeviceKind::Distance||d.mount.is_none()||!sources.insert(range){return Err(format!("Invalid range {range}"));}}
        let reserved=["TRACK_WIDTH","DRIVE_WHEEL_DIAMETER","TRACKING_ORIGIN","MOTOR_BALANCE","DRIVE_ENCODERS","PLANAR_ACCELERATION","SOURCE_RON","RANGE_NAMES","WHEEL_NAMES","IMU_NAME","SMART_PORTS"];
        for (k,v) in &self.settings{if !ident(k)||k.to_ascii_uppercase()!=*k||reserved.contains(&k.as_str())||upper.iter().any(|n|k==&format!("{n}_MOUNT")||k==&format!("{n}_PORT")||k==&format!("{n}_DIAMETER")||k==&format!("{n}_GEARING")){return Err(format!("Invalid or reserved setting name {k}"));}v.rust()?;}
        Ok(())
    }
    pub fn rust(&self,source:&str)->Result<String,String>{
        if &Self::parse(source)?!=self{return Err("Source and description differ".into());}
        self.validate()?;
        let mut s=String::from("// @generated by ozton-description. Edit robot.ron and regenerate.\n#[cfg(target_os = \"vexos\")] use ozton::math as ozton_math;\n#[cfg(not(target_os = \"vexos\"))] use ozton_math;\nuse ozton_math::{qty, geometry::DVec2, path::clearance::Footprint, uom::si::f64::{Length, Angle}, units::Vec3};\n");
        let g=&self.geometry;let d=&self.differential;
        writeln!(s,"#[cfg(not(target_os = \"vexos\"))]\npub const SOURCE_RON: &str = {source:?};").unwrap();
        writeln!(s,"pub const TRACK_WIDTH: Length = {};\npub const DRIVE_WHEEL_DIAMETER: Length = {};",d.track_width.rust(),d.wheel_diameter.rust()).unwrap();
        writeln!(s,"pub const TRACKING_ORIGIN: Vec3<Length> = Vec3::new({}, {}, {});",g.tracking_origin[0].rust(),g.tracking_origin[1].rust(),g.tracking_origin[2].rust()).unwrap();
        writeln!(s,"pub fn footprint() -> Option<Footprint> {{\n    Footprint::from_extents({}, {}, {}, {})\n        .and_then(|f| f.with_reference_offset(DVec2::new(TRACKING_ORIGIN.right.value, TRACKING_ORIGIN.forward.value)))\n}}",g.left.rust(),g.right.rust(),g.rear.rust(),g.front.rust()).unwrap();
        writeln!(s,"pub const MOTOR_BALANCE: bool = {};\npub const DRIVE_ENCODERS: bool = {};\npub const PLANAR_ACCELERATION: bool = {};",d.motor_balance,self.tracking.drive_encoders,self.tracking.planar_acceleration).unwrap();
        writeln!(s,"pub const RANGE_NAMES: &[&str] = &{:?};",self.tracking.ranges).unwrap();
        writeln!(s,"pub const WHEEL_NAMES: &[&str] = &{:?};",self.tracking.wheels.iter().map(|w|w.device.as_str()).collect::<Vec<_>>()).unwrap();
        writeln!(s,"pub const IMU_NAME: Option<&str> = {:?};",self.tracking.imu.as_deref()).unwrap();
        for d in &self.devices{
            let n=d.name.to_ascii_uppercase();writeln!(s,"pub const {n}_PORT: u8 = {};",d.port).unwrap();
            if let Some(m)=d.mount{writeln!(s,"pub const {n}_MOUNT: (Vec3<Length>, Angle) = (Vec3::new({}, {}, {}), {});",m.right.rust(),m.forward.rust(),m.up.rust(),m.yaw.rust()).unwrap();}
        }
        for w in &self.tracking.wheels{
            let n=w.device.to_ascii_uppercase();writeln!(s,"pub const {n}_DIAMETER: Length = {};\npub const {n}_GEARING: Option<f64> = {:?};",w.diameter.rust(),w.gearing).unwrap();
        }
        for(k,v)in &self.settings{let(t,e)=v.rust()?;writeln!(s,"pub const {k}: {t} = {e};").unwrap();}
        s.push_str("#[cfg(target_os = \"vexos\")]\nmacro_rules! device {\n");
        for d in &self.devices{if let Some(e)=constructor(d,"$p"){writeln!(s,"    ($p:ident, {}) => {{ {} }};",d.name,e).unwrap();}}
        s.push_str("}\n#[cfg(target_os = \"vexos\")]\npub(crate) use device;\n");
        s.push_str("#[cfg(target_os = \"vexos\")]\nmacro_rules! drive_motors {\n");
        for (side,motors)in [("left",&d.left),("right",&d.right)]{
            let expr=motors.iter().map(|m|self.device(&m.device).ok().and_then(|d|constructor(d,"$p")).ok_or("Invalid motor")).collect::<Result<Vec<_>,_>>()?.join(", ");
            writeln!(s,"    ($p:ident, {side}) => {{ [{expr}] }};").unwrap();
        }
        s.push_str("}\n#[cfg(target_os = \"vexos\")]\npub(crate) use drive_motors;\n");
        s.push_str("#[cfg(target_os = \"vexos\")]\nmacro_rules! drive_gearing {\n");
        for(side,motors)in [("left",&d.left),("right",&d.right)]{
            let expr=motors.iter().map(|m|{let(a,b)=m.gearing[0];let mut e=format!("WheelGearing::new({a}, {b})");for &(a,b)in &m.gearing[1..]{write!(e,".then({a}, {b})").unwrap();}e}).collect::<Vec<_>>().join(", ");
            writeln!(s,"    ({side}) => {{ [{expr}] }};").unwrap();
        }
        s.push_str("}\n#[cfg(target_os = \"vexos\")]\npub(crate) use drive_gearing;\n");
        s.push_str("#[cfg(target_os = \"vexos\")]\npub const SMART_PORTS: &[ozton::ui::menu::ExpectedPort] = {\n    use ozton::ui::menu::{ExpectedPort as P, PortDevice::*};\n    &[\n");
        let mut devices=self.devices.iter().collect::<Vec<_>>();devices.sort_by_key(|d|d.port);
        for d in devices{let kind=match d.kind{DeviceKind::Radio=>"Radio",DeviceKind::Motor(..)=>"Motor",DeviceKind::Rotation(_)=>"Rotation",DeviceKind::Inertial=>"Inertial",DeviceKind::Distance=>"Distance"};writeln!(s,"        P::new({}, {kind}, {:?}),",d.port,d.label).unwrap();}
        s.push_str("    ]\n};\n");
        self.hardware_rust(&mut s);
        Ok(s)
    }

    fn hardware_rust(&self, s: &mut String) {
        let tuple = |items: Vec<String>| if items.is_empty() { "()".into() } else { format!("({},)", items.join(", ")) };
        let drive = if self.tracking.drive_encoders { "(ozton::prelude::DifferentialTracking,)" } else { "()" };
        let imu = if self.tracking.imu.is_some() { "(ozton::prelude::InertialSensorTracking,)" } else { "()" };
        let ranges = tuple(self.tracking.ranges.iter().map(|_| "ozton::prelude::DistanceTracker".into()).collect());
        let wheels = tuple(self.tracking.wheels.iter().map(|_| "ozton::tracking::odometric::wheel::MountedWheel<ozton::prelude::TrackingWheel<vexide::prelude::RotationSensor>>".into()).collect());
        writeln!(s, "#[cfg(target_os = \"vexos\")]\npub type DriveModel = ozton::prelude::Differential<Footprint>;").unwrap();
        writeln!(s, "#[cfg(target_os = \"vexos\")]\npub type RobotTracking = ozton::prelude::Tracking<ozton::prelude::Sources<{drive}, {imu}, {ranges}, {wheels}>>;").unwrap();
        s.push_str(r#"#[cfg(target_os = "vexos")]
macro_rules! drive_and_tracking {
    ($p:ident) => {{
        use ozton::prelude::*;
        use ozton::tracking::odometric::wheel::MountedWheel;
        use vexide::prelude::*;
        use $crate::robot_config as config;
        let footprint = config::footprint().ok_or("invalid chassis footprint or survey origin")?;
        let left = config::drive_motors!($p, left);
        let right = config::drive_motors!($p, right);
        let left_gearing = config::drive_gearing!(left);
        let right_gearing = config::drive_gearing!(right);
        let model = Differential::new(left, right)
            .with_footprint(footprint)
            .with_motor_balance(config::MOTOR_BALANCE)
            .with_wheel_calibration(config::TRACK_WIDTH, config::DRIVE_WHEEL_DIAMETER, [&left_gearing, &right_gearing])?;
        let mounts = MountFrame::new().with_origin(config::TRACKING_ORIGIN);
        let builder = Tracking::builder();
"#);
        if self.tracking.drive_encoders { s.push_str("        let builder = builder.with_drive(model.encoder_source()?);\n"); }
        if let Some(imu) = &self.tracking.imu {
            let n = imu.to_ascii_uppercase();
            writeln!(s, "        let builder = builder.with_orientation(InertialSensorTracking::at_mount(config::device!($p, {imu}), mounts.mount(config::{n}_MOUNT)).with_planar_acceleration(config::PLANAR_ACCELERATION));").unwrap();
        }
        if !self.tracking.wheels.is_empty() {
            let wheels = tuple(self.tracking.wheels.iter().map(|w| {
                let d=&w.device; let n=d.to_ascii_uppercase();
                format!("MountedWheel::at_mount(config::device!($p, {d}), config::{n}_DIAMETER, config::{n}_GEARING, mounts.mount(config::{n}_MOUNT))")
            }).collect());
            writeln!(s, "        let builder = builder.with_extra({wheels});").unwrap();
        }
        if !self.tracking.ranges.is_empty() {
            let ranges = tuple(self.tracking.ranges.iter().map(|d| {
                let n=d.to_ascii_uppercase();
                format!("DistanceTracker::at_mount(config::device!($p, {d}), mounts.mount(config::{n}_MOUNT))")
            }).collect());
            writeln!(s, "        let builder = builder.with_ranges({ranges});").unwrap();
        }
        s.push_str(r#"        let tracking = builder.build().await?;
        (model, tracking)
    }};
}
#[cfg(target_os = "vexos")]
pub(crate) use drive_and_tracking;
"#);
    }
}
fn constructor(d:&Device,p:&str)->Option<String>{
    let port=format!("{p}.port_{}",d.port);
    Some(match d.kind{
        DeviceKind::Radio=>return None,
        DeviceKind::Motor(MotorKind::Exp,dir)=>format!("Motor::new_exp({port}, Direction::{dir:?})"),
        DeviceKind::Motor(gear,dir)=>format!("Motor::new({port}, Gearset::{gear:?}, Direction::{dir:?})"),
        DeviceKind::Rotation(dir)=>format!("RotationSensor::new({port}, Direction::{dir:?})"),
        DeviceKind::Inertial=>format!("InertialSensor::new({port})"),
        DeviceKind::Distance=>format!("DistanceSensor::new({port})"),
    })
}
pub fn source_path(root:&Path)->PathBuf{root.join("robot.ron")}
pub fn generated_path(root:&Path)->PathBuf{root.join("src/robot_config.rs")}
pub fn generate(root:&Path)->Result<PathBuf,String>{
    let source=fs::read_to_string(source_path(root)).map_err(|e|e.to_string())?;
    let robot=Robot::parse(&source)?;let code=robot.rust(&source)?;
    let path=generated_path(root);
    if path.exists(){let old=fs::read_to_string(&path).map_err(|e|e.to_string())?;if !old.starts_with("// @generated by ozton-description."){return Err("Refusing to overwrite handwritten src/robot_config.rs".into());}if old==code{return Ok(path);}}
    atomic(&path,code.as_bytes())?;Ok(path)
}
pub fn atomic(path:&Path,bytes:&[u8])->Result<(),String>{
    use std::io::Write;
    let mut tmp=tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new("."))).map_err(|e|e.to_string())?;
    tmp.write_all(bytes).map_err(|e|e.to_string())?;tmp.as_file().sync_all().map_err(|e|e.to_string())?;
    tmp.persist(path).map_err(|e|e.to_string())?;Ok(())
}

/// Scaffold the common build entrypoint for a sibling Ozton checkout. Existing
/// custom build scripts are never overwritten; use the shared support in them.
pub fn scaffold_build(root:&Path)->Result<PathBuf,String>{
    use std::io::Write;
    let root=root.canonicalize().map_err(|e|e.to_string())?;
    if !root.join("Cargo.toml").is_file(){return Err("Expected a Rust application folder".into());}
    if !root.join("../ozton/tools/robot-description/build_support.rs").is_file(){return Err("Expected a sibling Ozton checkout with shared build support".into());}
    if !source_path(&root).is_file(){return Err("Save robot.ron before generating build.rs".into());}
    if root.join("build.rs").exists(){return Err("Existing build.rs is preserved. Integrate the shared build support explicitly.".into());}
    generate(&root)?;
    let path=root.join("build.rs");
    let mut file=fs::OpenOptions::new().write(true).create_new(true).open(&path).map_err(|e|e.to_string())?;
    file.write_all(br#"// Generated Ozton application build entrypoint. Extend with custom route generators.
#[path = "../ozton/tools/robot-description/build_support.rs"]
mod build;

fn main() -> build::BuildResult {
    build::check_description()?;
    build::emit("OZTON_APP")?;
    Ok(())
}
"#).map_err(|e|e.to_string())?;
    Ok(path)
}
