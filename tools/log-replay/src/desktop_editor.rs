//! Editable robot configuration; project data remains the source of truth.
use egui_macroquad::egui as eg;
use ozton_hub::project::{Project,Mount,Cad};
use serde_json::Value;
use std::collections::BTreeMap;

#[derive(Default)]
pub struct Editor{tab:usize,json:String,json_key:String,json_error:String}
fn metres(ui:&mut eg::Ui,label:&str,value:&mut f32)->bool{
    let mut mm=*value*1000.0;
    let changed=ui.horizontal(|ui|{ui.label(label);ui.add(eg::DragValue::new(&mut mm).speed(0.5).suffix(" mm").fixed_decimals(2)).changed()}).inner;
    if changed{*value=mm/1000.0;}changed
}
fn optional(ui:&mut eg::Ui,label:&str,value:&mut Option<f64>,suffix:&str)->bool{
    let mut changed=false;
    ui.horizontal(|ui|{
        let mut enabled=value.is_some();if ui.checkbox(&mut enabled,label).changed(){*value=enabled.then_some(0.0);changed=true;}
        if let Some(v)=value{changed|=ui.add(eg::DragValue::new(v).speed(0.001).suffix(suffix).fixed_decimals(6)).changed();}
    });changed
}
fn ports(ui:&mut eg::Ui,label:&str,ports:&mut Vec<u8>)->bool{
    let mut changed=false;let mut remove=None;
    ui.horizontal_wrapped(|ui|{ui.label(label);
        for(i,p)in ports.iter_mut().enumerate(){ui.push_id(i,|ui|{changed|=ui.add(eg::DragValue::new(p).range(1..=21)).changed();if ui.small_button("×").clicked(){remove=Some(i);}});}
        if ui.small_button("+").clicked(){let next=(1..=21).find(|p|!ports.contains(p));if let Some(p)=next{ports.push(p);changed=true;}}
    });
    if let Some(i)=remove{ports.remove(i);changed=true;}changed
}
impl Editor{
    pub fn ui(&mut self,ui:&mut eg::Ui,p:&mut Project)->bool{
        let mut changed=ui.horizontal(|ui|{ui.label("Robot name");ui.text_edit_singleline(&mut p.name).changed()}).inner;
        crate::theme::tabs(ui,&mut self.tab,&["Geometry","Drivetrain","Smart ports","Tracking","Controllers","Mechanisms","CAD"]);
        ui.separator();
        match self.tab{
            0=>{
                ui.heading("Chassis survey");ui.label("Distances are measured relative to the tracked pose origin, not necessarily the geometric center.");
                changed|=metres(ui,"Width",&mut p.scene.robot_width_m);
                changed|=metres(ui,"Length",&mut p.scene.robot_length_m);
                changed|=metres(ui,"Height",&mut p.scene.robot_height_m);
                changed|=metres(ui,"Center right of tracking origin",&mut p.scene.robot_center_right_m);
                changed|=metres(ui,"Center forward of tracking origin",&mut p.scene.robot_center_forward_m);
                changed|=ui.checkbox(&mut p.geometry_measured,"Survey measurements verified").changed();
                ui.separator();ui.heading("Field");
                changed|=metres(ui,"Field width",&mut p.scene.width_m);
                changed|=metres(ui,"Field length",&mut p.scene.length_m);
                changed|=ui.checkbox(&mut p.scene.override_goals,"Override goals and field fixtures").changed();
                changed|=ui.checkbox(&mut p.scene.initial_objects,"Show nominal starting scoring objects").changed();
            }
            1=>{
                ui.heading("Drive train");
                changed|=ports(ui,"Left motor ports",&mut p.drive.left_motor_ports);
                changed|=ports(ui,"Right motor ports",&mut p.drive.right_motor_ports);
                changed|=optional(ui,"Effective wheel diameter",&mut p.drive.wheel_diameter_m," m");
                changed|=optional(ui,"Track width",&mut p.drive.track_width_m," m");
                changed|=optional(ui,"Wheel revolutions per motor revolution",&mut p.drive.wheel_per_motor_rev,"");
                let used:Vec<_>=p.drive.left_motor_ports.iter().chain(&p.drive.right_motor_ports).copied().collect();
                for port in used{let mut ratio=p.drive.wheel_per_motor_rev_by_port.get(&port).copied();if optional(ui,&format!("Port {port} ratio override"),&mut ratio,""){changed=true;if let Some(v)=ratio{p.drive.wheel_per_motor_rev_by_port.insert(port,v);}else{p.drive.wheel_per_motor_rev_by_port.remove(&port);}}}
                ui.label("Ratios are dimensionless. Unmeasured values may remain unset.");
            }
            2=>{
                ui.heading("Expected smart devices");ui.label("Specify the device or mechanism installed at each smart port.");
                eg::Grid::new("smart_port_grid").striped(true).num_columns(2).show(ui,|ui|{
                    for port in 1..=21{ui.label(format!("Port {port:02}"));let mut value=p.ports.get(&port).cloned().unwrap_or_default();if ui.text_edit_singleline(&mut value).changed(){changed=true;if value.trim().is_empty(){p.ports.remove(&port);}else{p.ports.insert(port,value);}}ui.end_row();}
                });
            }
            3=>{
                ui.heading("Range sensor survey");ui.label("Bearing is counterclockwise from robot-forward; −90° right, +90° left.");
                let mut remove=None;
                for(index,m)in &mut p.scene.sensors{
                    ui.push_id(index,|ui|{ui.collapsing(format!("Range index {index}"),|ui|{
                        changed|=metres(ui,"Right",&mut m.right_m);changed|=metres(ui,"Forward",&mut m.forward_m);changed|=metres(ui,"Height",&mut m.height_m);
                        changed|=ui.add(eg::DragValue::new(&mut m.bearing_deg).suffix("°").speed(1.0).prefix("Bearing ")).changed();
                        if ui.button("Remove mount").clicked(){remove=Some(index.clone());}
                    });});
                }
                if let Some(index)=remove{p.scene.sensors.remove(&index);changed=true;}
                if ui.button("Add range sensor").clicked(){let index=(0u32..).find(|i|!p.scene.sensors.contains_key(&i.to_string())).unwrap_or(0);p.scene.sensors.insert(index.to_string(),Mount{right_m:0.0,forward_m:0.0,bearing_deg:0.0,height_m:0.1});changed=true;}
                changed|=ui.checkbox(&mut p.scene.clockwise_heading,"Clockwise heading convention").changed();
                changed|=ui.add(eg::DragValue::new(&mut p.scene.range_max_age_s).speed(0.01).prefix("Maximum range age ").suffix(" s")).changed();
                ui.separator();changed|=self.map_editor(ui,"tracking",&mut p.tracking);
            }
            4=>{ui.heading("Controller configuration");ui.label("Structured settings are stored with the project; no firmware is generated or changed automatically.");changed|=self.map_editor(ui,"controllers",&mut p.controllers);}
            5=>{ui.heading("Mechanisms");changed|=self.map_editor(ui,"mechanisms",&mut p.mechanisms);}
            _=>{
                ui.heading("CAD reference");ui.label("An aligned CAD asset and joint metadata are reserved for future articulated replay. The current renderer uses the measured chassis cuboid.");
                if ui.button("Choose CAD model…").clicked(){if let Some(path)=rfd::FileDialog::new().add_filter("CAD / mesh",&["glb","gltf","step","stp","stl","obj"]).pick_file(){p.cad=Some(Cad{path,metres_per_unit:1.0,translation_right_forward_up_m:[0.0;3],rotation_xyzw:[0.0,0.0,0.0,1.0],joints:BTreeMap::new()});changed=true;}}
                if let Some(cad)=&mut p.cad{ui.label(cad.path.display().to_string());changed|=ui.add(eg::DragValue::new(&mut cad.metres_per_unit).speed(0.001).prefix("Metres per model unit ")).changed();
                    for(i,name)in ["Right","Forward","Up"].iter().enumerate(){changed|=ui.add(eg::DragValue::new(&mut cad.translation_right_forward_up_m[i]).speed(0.001).prefix(format!("{name} ")).suffix(" m")).changed();}
                    for(i,name)in ["Qx","Qy","Qz","Qw"].iter().enumerate(){changed|=ui.add(eg::DragValue::new(&mut cad.rotation_xyzw[i]).speed(0.01).prefix(format!("{name} "))).changed();}
                    changed|=self.map_editor(ui,"joints",&mut cad.joints);
                    if ui.button("Remove CAD reference").clicked(){p.cad=None;changed=true;}
                }
            }
        }
        ui.separator();ui.heading("Validation");
        match p.validate(){Ok(warnings)=>{ui.colored_label(crate::theme::Palette::from_ui(ui).green,"MANIFEST VALID");for w in warnings{ui.label(w);}},Err(e)=>{ui.colored_label(crate::theme::Palette::from_ui(ui).red,e);}}
        changed
    }
    fn map_editor(&mut self,ui:&mut eg::Ui,key:&str,map:&mut BTreeMap<String,Value>)->bool{
        if self.json_key!=key{self.json_key=key.to_owned();self.json=serde_json::to_string_pretty(map).unwrap_or_else(|_|"{}".into());self.json_error.clear();}
        ui.add(eg::TextEdit::multiline(&mut self.json).code_editor().desired_rows(12).desired_width(f32::INFINITY));
        let mut changed=false;
        ui.horizontal(|ui|{if crate::theme::primary(ui,"Apply settings").clicked(){match serde_json::from_str::<BTreeMap<String,Value>>(&self.json){Ok(v)=>{*map=v;changed=true;self.json_error.clear();},Err(e)=>self.json_error=e.to_string()}}if ui.button("Reload saved values").clicked(){self.json=serde_json::to_string_pretty(map).unwrap_or_default();self.json_error.clear();}});
        if !self.json_error.is_empty(){ui.colored_label(crate::theme::Palette::from_ui(ui).red,&self.json_error);}
        changed
    }
}

impl Editor {
    /// Visualization metadata is independent of the measured RON hardware.
    pub fn metadata_ui(&mut self, ui: &mut eg::Ui, p: &mut Project) -> bool {
        let mut changed = metres(ui,"Field width",&mut p.scene.width_m);
        changed |= metres(ui,"Field length",&mut p.scene.length_m);
        changed |= ui.checkbox(&mut p.scene.override_goals,"Override goals and field fixtures").changed();
        changed |= ui.checkbox(&mut p.scene.initial_objects,"Show starting scoring objects").changed();
        changed |= ui.add(eg::DragValue::new(&mut p.scene.range_max_age_s).speed(0.01).prefix("Maximum range age ").suffix(" s")).changed();
        ui.separator();
        ui.heading("CAD reference");
        ui.label("Visual reference only. Hardware measurements are in robot.ron.");
        if ui.button("Choose CAD model").clicked() {
            if let Some(path)=rfd::FileDialog::new().add_filter("CAD / mesh",&["glb","gltf","step","stp","stl","obj"]).pick_file(){
                p.cad=Some(Cad{path,metres_per_unit:1.0,translation_right_forward_up_m:[0.0;3],rotation_xyzw:[0.0,0.0,0.0,1.0],joints:BTreeMap::new()});changed=true;
            }
        }
        if let Some(cad)=&mut p.cad{
            ui.label(cad.path.display().to_string());
            changed|=ui.add(eg::DragValue::new(&mut cad.metres_per_unit).speed(0.001).prefix("Metres per model unit ")).changed();
            for(i,name)in ["Right","Forward","Up"].iter().enumerate(){changed|=ui.add(eg::DragValue::new(&mut cad.translation_right_forward_up_m[i]).speed(0.001).prefix(format!("{name} ")).suffix(" m")).changed();}
            for(i,name)in ["Qx","Qy","Qz","Qw"].iter().enumerate(){changed|=ui.add(eg::DragValue::new(&mut cad.rotation_xyzw[i]).speed(0.01).prefix(format!("{name} "))).changed();}
            if ui.button("Remove CAD reference").clicked(){p.cad=None;changed=true;}
        }
        changed
    }
}
