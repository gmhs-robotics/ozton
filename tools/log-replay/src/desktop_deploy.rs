use egui_macroquad::egui as eg;
use ozton_hub::deploy::{self,Artifact,Firmware};
use std::{path::{Path,PathBuf},sync::mpsc};
use crate::theme;
enum Message{Line(String),Done(Result<Artifact,String>)}
#[derive(Default)]
pub struct Deployment{
    root:Option<PathBuf>,firmware:Option<Firmware>,artifacts:Vec<Artifact>,selected:Option<String>,
    logging:bool,nix:bool,slot:u8,cold:bool,busy:Option<mpsc::Receiver<Message>>,
    console:Vec<String>,status:String,confirm:bool,
}
impl Deployment{
    pub fn busy(&self)->bool{self.busy.is_some()}
    pub fn set_root(&mut self,root:Option<&Path>){
        if self.busy(){return;}
        let root=root.map(Path::to_path_buf);
        if self.root==root{return;}
        *self=Self::default();self.root=root;
        if let Some(root)=&self.root{
            self.nix=root.join("flake.nix").exists();
            match deploy::discover(root){Ok(f)=>{self.slot=f.slot;self.firmware=Some(f);},Err(e)=>self.status=e}
            self.refresh();
        }
    }
    fn refresh(&mut self){
        if let Some(root)=&self.root{match deploy::artifacts(root){Ok(items)=>{self.artifacts=items;if !self.artifacts.iter().any(|a|Some(&a.id)==self.selected.as_ref()){self.selected=self.artifacts.first().map(|a|a.id.clone());}},Err(e)=>self.status=e}}
    }
    fn launch(&mut self,upload:bool){
        if self.busy(){return;}
        let Some(root)=self.root.clone()else{return;};
        let id=self.selected.clone();
        let(logging,nix,slot,cold)=(self.logging,self.nix,self.slot,self.cold);
        let(tx,rx)=mpsc::channel();
        self.console.clear();self.busy=Some(rx);self.status=if upload{"Uploading cached firmware".into()}else{"Building release firmware".into()};
        std::thread::spawn(move||{
            let log=|line:&str|{let _=tx.send(Message::Line(line.to_owned()));};
            let result=if upload{match id{Some(id)=>deploy::upload(&root,&id,slot,cold,log),None=>Err("Select a staged binary".into())}}else{deploy::build(&root,logging,nix,log)};
            let _=tx.send(Message::Done(result));
        });
    }
    pub fn poll(&mut self){
        let mut complete=None;
        if let Some(rx)=&self.busy{
            for _ in 0..1000{match rx.try_recv(){
                Ok(Message::Line(line))=>{self.console.push(line);if self.console.len()>4000{self.console.drain(..1000);}},
                Ok(Message::Done(result))=>{complete=Some(result);break;},
                Err(mpsc::TryRecvError::Empty)=>break,
                Err(mpsc::TryRecvError::Disconnected)=>{complete=Some(Err("Deployment worker stopped".into()));break;}
            }}
        }
        if let Some(result)=complete{
            self.busy=None;
            match result{Ok(a)=>{self.status="Operation complete".into();self.refresh();self.selected=Some(a.id);},Err(e)=>self.status=e}
        }
    }
    pub fn ui(&mut self,ui:&mut eg::Ui){
        theme::section(ui,"Build & deploy","Prepare firmware before the robot arrives. Transfer only the selected staged binary.");
        let p=theme::Palette::from_ui(ui);
        if let Some(root)=&self.root{ui.label(root.display().to_string());}else{ui.label("Open an existing Rust application folder first.");return;}
        if let Some(f)=&self.firmware{
            ui.label(format!("{} / {} / thumbv7a-vex-v5 / release",f.package,f.binary));
            ui.label(format!("Default slot {} / {} / {}",f.slot,if f.differential{"DIFFERENTIAL"}else{"FULL BINARY"},if f.compress{"GZIP"}else{"UNCOMPRESSED"}));
        }
        ui.add_enabled_ui(!self.busy(),|ui|{
            theme::panel(ui).show(ui,|ui|{
                theme::eyebrow(ui,"01 / BUILD");
                ui.add_enabled(self.firmware.as_ref().is_some_and(|f|f.logging_available),eg::Checkbox::new(&mut self.logging,"Enable logging feature"));
                ui.checkbox(&mut self.nix,"Build inside the application's Nix shell");
                if ui.add_enabled(self.firmware.is_some(),eg::Button::new("BUILD RELEASE / STAGE")).clicked(){self.launch(false);}
                ui.small("Build scripts execute locally. Only open trusted Rust projects. No device required.");
            });
            theme::panel(ui).show(ui,|ui|{
                theme::eyebrow(ui,"02 / SELECT PREBUILT FIRMWARE");
                if ui.button("Refresh staged builds").clicked(){self.refresh();}
                eg::ScrollArea::vertical().id_salt("builds").max_height(180.0).show(ui,|ui|{
                    for a in &self.artifacts{
                        let hash=a.sha256.get(..12).unwrap_or(&a.sha256);
                        let revision=a.source_revision.as_deref().and_then(|r|r.get(..8)).unwrap_or("unknown");
                        ui.selectable_value(&mut self.selected,Some(a.id.clone()),format!("{} / {} / {:.1} KiB / {}",revision,if a.logging{"LOGGING"}else{"COMPETITION"},a.bytes as f64/1024.0,hash)).on_hover_text(format!("{}\n{}\nSource dirty: {:?}",a.id,a.sha256,a.source_dirty));
                    }
                });
                if self.artifacts.is_empty(){ui.label("No staged builds. Build first.");}
                if let Some(a)=self.artifacts.iter().find(|a|Some(&a.id)==self.selected.as_ref()){
                    ui.monospace(&a.sha256);ui.label(format!("Ozton: {}",a.ozton_revision.as_deref().unwrap_or("unknown")));
                }
            });
            theme::panel(ui).show(ui,|ui|{
                theme::eyebrow(ui,"03 / UPLOAD ONLY");
                ui.horizontal(|ui|{ui.label("Brain slot");ui.add(eg::DragValue::new(&mut self.slot).range(1..=8));ui.checkbox(&mut self.cold,"Refresh differential base");});
                ui.label("Connect exactly one Brain or Controller. Keep robot disabled.");
                if ui.add_enabled(self.selected.is_some(),eg::Button::new("UPLOAD SELECTED BUILD")).clicked(){self.confirm=true;}
                ui.small("No compile or automatic start. Binary checksum is verified before transfer.");
            });
        });
        if self.confirm{
            let mut action=0;
            eg::Window::new("Confirm firmware upload").collapsible(false).show(ui.ctx(),|ui|{
                ui.label(format!("Overwrite slot {} with selected staged binary?",self.slot));
                ui.monospace(self.selected.as_deref().unwrap_or("No build"));
                ui.horizontal(|ui|{if theme::primary(ui,"Upload now").clicked(){action=1;}if ui.button("Cancel").clicked(){action=2;}});
            });
            if action!=0{self.confirm=false;if action==1{self.launch(true);}}
        }
        ui.separator();if self.busy(){ui.spinner();}ui.colored_label(p.accent,&self.status);
        eg::ScrollArea::vertical().id_salt("deploy_console").max_height(350.0).stick_to_bottom(true).show(ui,|ui|{for line in &self.console{ui.monospace(line);}});
    }
}
