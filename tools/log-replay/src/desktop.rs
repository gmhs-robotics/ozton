//! Primary interactive application. No arguments required.
pub use ozton_hub::log;
mod layout;
mod models;
mod scene;
mod desktop_editor;
mod desktop_replay;
mod desktop_tuning;
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use ozton_hub::{project::{self,Project,Config},analysis};
use std::{path::{Path,PathBuf},fs,sync::mpsc};
use serde::{Serialize,Deserialize};
use serde_json::Value;

#[derive(Clone,Copy,PartialEq,Eq)]
enum Page{Home,Robot,Runs,Replay,Analysis,Tuning,Settings}
impl Page{
    const ALL:[(Self,&'static str);7]=[(Self::Home,"Overview"),(Self::Robot,"Robot setup"),(Self::Runs,"Run library"),(Self::Replay,"3D replay"),(Self::Analysis,"Diagnostics"),(Self::Tuning,"Calibration & tuning"),(Self::Settings,"Settings")];
}
#[derive(Default,Serialize,Deserialize)]
#[serde(default)]
struct Preferences{recent:Vec<PathBuf>,light:bool,last_project:Option<PathBuf>}
fn prefs_path()->PathBuf{
    std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from)
        .or_else(||std::env::var_os("HOME").map(|p|PathBuf::from(p).join(".config")))
        .or_else(||std::env::var_os("APPDATA").map(PathBuf::from))
        .unwrap_or_else(||PathBuf::from(".")).join("ozton-hub/settings.json")
}
fn write_json(path:&Path,value:&impl Serialize)->Result<(),String>{
    let mut temp=tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new("."))).map_err(|e|e.to_string())?;
    serde_json::to_writer_pretty(temp.as_file_mut(),value).map_err(|e|e.to_string())?;
    temp.as_file().sync_all().map_err(|e|e.to_string())?;
    temp.persist(path).map_err(|e|e.to_string())?;Ok(())
}
fn open_dialog(ext:&[&str])->Option<PathBuf>{rfd::FileDialog::new().add_filter("Supported files",ext).pick_file()}
struct Loaded{path:PathBuf,sessions:Vec<log::Session>,reports:Vec<Value>}
impl Loaded{
    fn read(path:PathBuf)->Result<Self,String>{
        let sessions=log::read(&path).map_err(|e|e.to_string())?;
        if sessions.is_empty()||sessions.iter().all(|s|s.rows.is_empty()){return Err("No complete records found".into());}
        let reports=sessions.iter().map(analysis::summary).collect();
        Ok(Self{path,sessions,reports})
    }
}
struct App{
    prefs:Preferences,page:Page,project:Option<Project>,manifest:Option<PathBuf>,dirty:bool,
    new_name:String,show_new:bool,pending_project:Option<PathBuf>,
    loaded:Option<Loaded>,loading:Option<mpsc::Receiver<Result<Loaded,String>>>,
    runs:Vec<PathBuf>,run_filter:String,session:usize,
    status:String,error:Option<String>,
    editor:desktop_editor::Editor,replay:desktop_replay::Replay,tuning:desktop_tuning::Tuning,
    assets:Option<models::Assets>,assets_key:String,viewport:Option<eg::Rect>,
    effective:Config,diagnostic_filter:String,analysis_tab:usize,
    comparison:Option<Value>,comparing:Option<mpsc::Receiver<Result<Value,String>>>,
}
impl App{
    fn new()->Self{
        let prefs=fs::File::open(prefs_path()).ok().and_then(|f|serde_json::from_reader(f).ok()).unwrap_or_default();
        let mut app=Self{prefs,page:Page::Home,project:None,manifest:None,dirty:false,new_name:"New robot".into(),show_new:false,pending_project:None,loaded:None,loading:None,runs:vec![],run_filter:String::new(),session:0,status:"Ready".into(),error:None,editor:Default::default(),replay:Default::default(),tuning:Default::default(),assets:None,assets_key:String::new(),viewport:None,effective:Config::default(),diagnostic_filter:String::new(),analysis_tab:0,comparison:None,comparing:None};
        // A stale recent project must never prevent launch.
        if let Some(path)=app.prefs.last_project.clone(){if path.is_file(){app.open_project(path);}}
        app
    }
    fn fail(&mut self,error:impl ToString){self.error=Some(error.to_string());}
    fn persist_preferences(&mut self){
        let p=prefs_path();
        if let Some(parent)=p.parent(){if let Err(e)=fs::create_dir_all(parent){self.fail(e);return;}}
        if let Err(e)=write_json(&p,&self.prefs){self.fail(e);}
    }
    fn open_project(&mut self,path:PathBuf){
        if self.dirty{self.pending_project=Some(path);return;}
        match project::load(&path){
            Ok(p)=>{
                self.project=Some(p);self.manifest=Some(path.clone());self.dirty=false;self.loaded=None;self.loading=None;self.comparison=None;self.comparing=None;self.session=0;self.replay.reset();self.tuning=Default::default();self.editor=Default::default();self.assets_key.clear();
                self.prefs.recent.retain(|v|v!=&path);self.prefs.recent.insert(0,path.clone());self.prefs.recent.truncate(12);self.prefs.last_project=Some(path);
                self.refresh_runs();self.persist_preferences();self.page=Page::Home;self.status="Project opened".into();
            }
            Err(e)=>self.fail(e),
        }
    }
    fn save(&mut self)->bool{
        let (Some(p),Some(path))=(&self.project,&self.manifest)else{return true;};
        match p.validate().and_then(|_|write_json(path,p)){
            Ok(())=>{self.dirty=false;self.status="Project saved".into();true}
            Err(e)=>{self.fail(e);false}
        }
    }
    fn root(&self)->Option<&Path>{self.manifest.as_deref()?.parent()}
    fn refresh_runs(&mut self){
        self.runs=self.root().and_then(|root|fs::read_dir(root.join("runs")).ok()).into_iter().flatten().filter_map(Result::ok).map(|e|e.path()).filter(|p|p.is_file()&&p.extension().and_then(|v|v.to_str()).is_some_and(|s|s.eq_ignore_ascii_case("log"))).collect();
        self.runs.sort();
    }
    fn load_run(&mut self,path:PathBuf){
        if self.loading.is_some(){return;}
        let(tx,rx)=mpsc::channel();self.loading=Some(rx);self.status=format!("Reading {}",path.display());
        std::thread::spawn(move||{let _=tx.send(Loaded::read(path));});
    }
    fn poll(&mut self){
        let result=self.loading.as_ref().map(|rx|rx.try_recv());
        match result{
            Some(Ok(Ok(run)))=>{self.loaded=Some(run);self.session=0;self.replay.reset();self.tuning=Default::default();self.page=Page::Replay;self.status="Run loaded".into();self.loading=None;}
            Some(Ok(Err(e)))=>{self.fail(e);self.loading=None;self.status="Run load failed".into();}
            Some(Err(mpsc::TryRecvError::Disconnected))=>{self.loading=None;self.fail("Run loader stopped unexpectedly");}
            _=>{}
        }
    }
    fn compare_dialog(&mut self){
        if self.comparing.is_some(){return;}
        let Some(paths)=rfd::FileDialog::new().add_filter("Ozton logs",&["log"]).pick_files()else{return;};
        if paths.len()<2{self.fail("Select at least two recordings for comparison");return;}
        let(tx,rx)=mpsc::channel();self.comparing=Some(rx);self.status="Comparing runs".into();
        std::thread::spawn(move||{
            let result=(||{
                let mut runs=Vec::new();
                for path in paths{let run=Loaded::read(path)?;runs.push(serde_json::json!({"path":run.path,"sessions":run.reports}));}
                Ok(serde_json::json!({"schema_version":1,"runs":runs,"warning":"Compare equivalent trials; estimated pose is not ground truth."}))
            })();let _=tx.send(result);
        });
    }
    fn poll_comparison(&mut self){
        match self.comparing.as_ref().map(|r|r.try_recv()){
            Some(Ok(Ok(v)))=>{self.comparison=Some(v);self.comparing=None;self.status="Comparison ready".into();self.page=Page::Analysis;self.analysis_tab=5;}
            Some(Ok(Err(e)))=>{self.comparing=None;self.fail(e);self.status="Comparison failed".into();}
            Some(Err(mpsc::TryRecvError::Disconnected))=>{self.comparing=None;self.fail("Comparison worker stopped");}
            _=>{}
        }
    }
    fn import_dialog(&mut self){
        let Some(paths)=rfd::FileDialog::new().add_filter("Ozton logs",&["log"]).pick_files()else{return;};
        if let Some(root)=self.root().map(Path::to_path_buf){
            let mut count=0;let mut errors=vec![];
            for path in paths{match project::import(&root,&path){Ok(_)=>count+=1,Err(e)=>errors.push(format!("{}: {e}",path.display()))}}
            self.refresh_runs();self.status=format!("Imported {count} run(s)");
            if !errors.is_empty(){self.fail(errors.join("\n"));}
            self.page=Page::Runs;
        }else if let Some(path)=paths.into_iter().next(){self.load_run(path);}
    }
    fn export_report(&mut self){
        let Some(run)=&self.loaded else{return;};
        if let Some(path)=rfd::FileDialog::new().set_file_name("run-report.json").add_filter("JSON",&["json"]).save_file(){
            let report=serde_json::json!({"schema_version":1,"path":run.path,"sessions":run.reports});
            match write_json(&path,&report){Ok(())=>self.status="Report exported".into(),Err(e)=>self.fail(e)}
        }
    }
    fn session(&self)->Option<&log::Session>{self.loaded.as_ref()?.sessions.get(self.session)}
    fn refresh_geometry(&mut self){
        let mut cfg=self.project.as_ref().map(|p|p.scene.clone()).unwrap_or_default();
        if self.page!=Page::Robot {if let Some(s)=self.session(){cfg=cfg.for_session(s);}}
        let asset_dir=cfg.asset_dir.as_ref().map(PathBuf::from).map(|p|if p.is_relative(){self.root().unwrap_or(Path::new(".")).join(p)}else{p})
            .or_else(||std::env::var_os("OZTON_HUB_ASSETS").map(PathBuf::from));
        let key=format!("{:?}|{}|{}|{}",asset_dir,cfg.width_m,cfg.length_m,cfg.override_goals);
        if self.assets_key!=key{
            self.assets_key=key;
            self.assets=if cfg.validate().is_ok(){match asset_dir{Some(dir)=>models::Assets::load(&dir,cfg.width_m,cfg.length_m,cfg.override_goals,true).ok(),None=>models::Assets::bundled(cfg.width_m,cfg.length_m,cfg.override_goals).ok()}}else{None};
        }
        self.effective=cfg;
    }
    fn ui(&mut self,ctx:&eg::Context){
        self.viewport=None;
        eg::TopBottomPanel::top("menu").show(ctx,|ui|{
            eg::menu::bar(ui,|ui|{
                ui.menu_button("File",|ui|{
                    if ui.button("New robot project…").clicked(){self.show_new=true;ui.close_menu();}
                    if ui.button("Open robot project…").clicked(){if let Some(p)=open_dialog(&["json"]){self.open_project(p);}ui.close_menu();}
                    if ui.add_enabled(self.project.is_some(),eg::Button::new("Save project")).clicked(){self.save();ui.close_menu();}
                    ui.separator();
                    if ui.button("Open log…").clicked(){if let Some(p)=open_dialog(&["log"]){self.load_run(p);}ui.close_menu();}
                    if ui.button("Import logs…").clicked(){self.import_dialog();ui.close_menu();}
                    if ui.add_enabled(self.loaded.is_some(),eg::Button::new("Export run report…")).clicked(){self.export_report();ui.close_menu();}
                });
                ui.menu_button("View",|ui|{for(page,name)in Page::ALL{if ui.button(name).clicked(){self.page=page;ui.close_menu();}}});
                ui.menu_button("Help",|ui|{ui.label("Right drag: orbit");ui.label("Middle drag: pan");ui.label("Scroll: zoom");ui.separator();ui.label("Agent interface: ozton-hub mcp");});
                ui.separator();ui.strong("OZTON / ROBOT HUB");
                ui.with_layout(eg::Layout::right_to_left(eg::Align::Center),|ui|{ui.label(self.project.as_ref().map(|p|p.name.as_str()).unwrap_or("No project"));if self.dirty{ui.colored_label(eg::Color32::YELLOW,"Unsaved");}});
            });
        });
        eg::TopBottomPanel::bottom("status").show(ctx,|ui|{ui.horizontal(|ui|{if self.loading.is_some()||self.comparing.is_some(){ui.spinner();}ui.label(&self.status);ui.with_layout(eg::Layout::right_to_left(eg::Align::Center),|ui|{ui.small("Local workspace · no robot commands sent");});});});
        eg::SidePanel::left("navigation").resizable(true).default_width(205.0).show(ctx,|ui|{
            ui.add_space(10.0);ui.heading("Workspace");ui.add_space(12.0);
            for (page,name) in Page::ALL{if ui.selectable_label(self.page==page,name).clicked(){self.page=page;}}
            ui.separator();
            if let Some(path)=&self.manifest{ui.small(path.display().to_string());}
            if let Some(run)=&self.loaded{ui.add_space(8.0);ui.strong("Active run");ui.label(run.path.file_name().unwrap_or_default().to_string_lossy());ui.label(format!("{} session(s)",run.sessions.len()));}
        });
        if self.page==Page::Replay && self.loaded.is_some(){
            self.replay_ui(ctx);
        }else if self.page==Page::Robot && self.project.is_some(){
            eg::SidePanel::right("robot_editor").resizable(true).default_width(510.0).show(ctx,|ui|{eg::ScrollArea::vertical().show(ui,|ui|self.robot_ui(ui));});
            eg::CentralPanel::default().frame(eg::Frame::NONE).show(ctx,|ui|{
                let rect=ui.available_rect_before_wrap();self.viewport=Some(rect);
                let response=ui.allocate_rect(rect,eg::Sense::click_and_drag());self.replay.camera_input(ui,&response,rect);
            });
        }else{
            eg::CentralPanel::default().show(ctx,|ui|{
                eg::ScrollArea::vertical().auto_shrink([false,false]).show(ui,|ui|{
                    match self.page{
                        Page::Home=>self.home(ui),
                        Page::Robot=>self.robot_ui(ui),
                        Page::Runs=>self.runs_ui(ui),
                        Page::Replay if self.loaded.is_none()=>{ui.heading("Open a recorded run");ui.label("Select a .log from your run library or open one directly.");if ui.button("Open log…").clicked(){if let Some(p)=open_dialog(&["log"]){self.load_run(p);}}},
                        Page::Analysis=>self.analysis_ui(ui),
                        Page::Tuning=>{let run=self.loaded.as_ref().and_then(|r|r.sessions.get(self.session));self.tuning.ui(ui,run);},
                        Page::Settings=>self.settings_ui(ui,ctx),
                        _=>{}
                    }
                });
            });
        }
        if self.show_new{
            let mut open=true;let mut create=false;
            eg::Window::new("Create robot project").collapsible(false).resizable(false).open(&mut open).show(ctx,|ui|{
                ui.label("Robot name");ui.text_edit_singleline(&mut self.new_name);ui.label("Choose a dedicated project directory. Existing manifests are never overwritten.");
                if ui.add_enabled(!self.new_name.trim().is_empty()&&!self.dirty,eg::Button::new("Choose folder and create…")).clicked(){create=true;}
                if self.dirty{ui.label("Save the current project before creating another.");}
            });
            if create{if let Some(root)=rfd::FileDialog::new().pick_folder(){match project::init(&root,self.new_name.trim().into()){Ok(_)=>{self.open_project(root.join("robot.json"));self.page=Page::Robot;self.show_new=false;},Err(e)=>self.fail(e)}}}
            if !open{self.show_new=false;}
        }
        if let Some(path)=self.pending_project.clone(){
            let mut action=0;
            eg::Window::new("Unsaved changes").collapsible(false).resizable(false).show(ctx,|ui|{
                ui.label("Save changes before switching projects?");
                ui.horizontal(|ui|{if ui.button("Save and open").clicked(){action=1;}if ui.button("Discard and open").clicked(){action=2;}if ui.button("Cancel").clicked(){action=3;}});
            });
            if action==1&&self.save()||action==2{self.dirty=false;self.pending_project=None;self.open_project(path);}else if action==3{self.pending_project=None;}
        }
        if let Some(error)=self.error.clone(){
            let mut close=false;
            eg::Window::new("Robot Hub").collapsible(false).show(ctx,|ui|{ui.colored_label(eg::Color32::LIGHT_RED,error);if ui.button("Dismiss").clicked(){close=true;}});
            if close{self.error=None;}
        }
    }
    fn home(&mut self,ui:&mut eg::Ui){
        ui.heading("Robot engineering workspace");ui.label("Configure a robot, collect recordings, diagnose a run, and validate tuning.");ui.add_space(15.0);
        ui.horizontal(|ui|{if ui.button("New robot project…").clicked(){self.show_new=true;}if ui.button("Open project…").clicked(){if let Some(p)=open_dialog(&["json"]){self.open_project(p);}}if ui.button("Open standalone log…").clicked(){if let Some(p)=open_dialog(&["log"]){self.load_run(p);}}});
        ui.add_space(20.0);
        if let Some(p)=&self.project{ui.heading(&p.name);ui.label(format!("{} imported runs · {} configured sensor mounts",self.runs.len(),p.scene.sensors.len()));ui.horizontal(|ui|{if ui.button("Configure robot").clicked(){self.page=Page::Robot;}if ui.button("Import recordings").clicked(){self.import_dialog();}if ui.button("Browse runs").clicked(){self.page=Page::Runs;}});}
        ui.separator();ui.heading("Recent projects");
        for path in self.prefs.recent.clone(){if ui.button(path.display().to_string()).clicked(){self.open_project(path);}}
    }
    fn robot_ui(&mut self,ui:&mut eg::Ui){
        ui.horizontal(|ui|{ui.heading("Robot configuration");if ui.add_enabled(self.dirty,eg::Button::new("Save")).clicked(){self.save();}});
        if let Some(project)=&mut self.project{if self.editor.ui(ui,project){self.dirty=true;}}
        else{ui.label("Create or open a robot project to edit its configuration.");if ui.button("New project…").clicked(){self.show_new=true;}}
    }
    fn runs_ui(&mut self,ui:&mut eg::Ui){
        ui.heading("Run library");ui.horizontal(|ui|{if ui.button("Import logs…").clicked(){self.import_dialog();}if ui.button("Refresh").clicked(){self.refresh_runs();}ui.label("Filter");ui.text_edit_singleline(&mut self.run_filter);});
        let filter=self.run_filter.to_lowercase();let mut selected=None;
        for path in &self.runs{
            let name=path.file_name().unwrap_or_default().to_string_lossy();
            if !name.to_lowercase().contains(&filter){continue;}
            ui.horizontal(|ui|{if ui.button(name.as_ref()).clicked(){selected=Some(path.clone());}ui.small(format!("{:.2} MiB",fs::metadata(path).map(|m|m.len()).unwrap_or(0) as f64/1048576.0));});
        }
        if let Some(path)=selected{self.load_run(path);}
        if self.runs.is_empty(){ui.label("No imported runs. Use Import logs or open a standalone recording.");}
    }
    fn analysis_ui(&mut self,ui:&mut eg::Ui){
        ui.horizontal(|ui|{ui.heading("Run diagnostics");if ui.button("Export JSON…").clicked(){self.export_report();}if ui.button("Compare recordings…").clicked(){self.compare_dialog();}});
        ui.horizontal_wrapped(|ui|{for(i,name)in ["Overview","Timeline","Sensor health","Profiling","Raw summary","Compare"].iter().enumerate(){ui.selectable_value(&mut self.analysis_tab,i,*name);}});
        if self.analysis_tab==5{
            ui.heading("Run comparison");
            if let Some(value)=&self.comparison{
                if ui.button("Export comparison…").clicked(){if let Some(path)=rfd::FileDialog::new().set_file_name("run-comparison.json").save_file(){if let Err(e)=write_json(&path,value){ui.colored_label(eg::Color32::LIGHT_RED,e);}}}
                if let Some(runs)=value["runs"].as_array(){
                    eg::Grid::new("comparison_table").striped(true).show(ui,|ui|{
                        for name in ["Recording","Session","Duration","Rows","Warnings","Errors","Route outcomes"]{ui.strong(name);}ui.end_row();
                        for r in runs{if let Some(sessions)=r["sessions"].as_array(){for(i,s)in sessions.iter().enumerate(){
                            ui.label(r["path"].as_str().and_then(|p|Path::new(p).file_name()).and_then(|p|p.to_str()).unwrap_or("?"));
                            ui.label((i+1).to_string());ui.label(format!("{:.3} s",s["duration_s"].as_f64().unwrap_or(0.0)));
                            ui.label(s["decoded_rows"].to_string());ui.label(s["warnings"].to_string());ui.label(s["errors"].to_string());
                            ui.label(s["routes"].as_array().map(|a|a.iter().filter_map(|v|v["outcome"].as_str()).collect::<Vec<_>>().join("; ")).unwrap_or_default());ui.end_row();
                        }}}
                    });
                }
                ui.collapsing("Full comparison data",|ui|value_ui(ui,value));
            }else{ui.label("Select at least two logs. The comparison uses each run's recorded evidence, not simulated outcomes.");}
            return;
        }
        let Some(run)=&self.loaded else{ui.label("Open a log or compare recordings to begin.");return;};
        eg::ComboBox::from_id_salt("diagnostic_session").selected_text(format!("Session {}",self.session+1)).show_ui(ui,|ui|{for i in 0..run.sessions.len(){ui.selectable_value(&mut self.session,i,format!("Session {}",i+1));}});
        let report=&run.reports[self.session];
        match self.analysis_tab{
            0=>{ui.heading(format!("{:.3} seconds",report["duration_s"].as_f64().unwrap_or(0.0)));ui.label(format!("{} decoded rows · {} warnings · {} errors",report["decoded_rows"],report["warnings"],report["errors"]));for key in ["mode_intervals","routes","registration","build"]{ui.collapsing(key,|ui|{value_ui(ui,&report[key]);});}},
            1=>{ui.text_edit_singleline(&mut self.diagnostic_filter);let s=&run.sessions[self.session];let filter=self.diagnostic_filter.to_lowercase();for row in s.rows.iter().filter(|r|analysis::event(r)){let title=analysis::event_title(row);if title.to_lowercase().contains(&filter){ui.horizontal(|ui|{if ui.button(format!("{:.3}",row.time.unwrap_or(0.0))).clicked(){self.replay.t=row.time.unwrap_or(0.0);self.page=Page::Replay;}ui.label(title);});}}},
            2=>{for key in ["range_status_counts","distance_port_counts","localization_status_counts"]{ui.heading(key);value_ui(ui,&report[key]);}},
            3=>value_ui(ui,&report["profile_peak_by_stage"]),
            _=>value_ui(ui,report)
        }
    }
    fn settings_ui(&mut self,ui:&mut eg::Ui,ctx:&eg::Context){
        ui.heading("Settings");if ui.checkbox(&mut self.prefs.light,"Light interface").changed(){ctx.set_visuals(if self.prefs.light{eg::Visuals::light()}else{eg::Visuals::dark()});self.persist_preferences();}
        ui.label(format!("Preferences: {}",prefs_path().display()));ui.separator();ui.heading("Agent connection");
        ui.label("Use the separate headless ozton-hub executable. The GUI and MCP tools share the same project and analysis engine.");
        if ui.button("Copy MCP arguments").clicked(){ui.ctx().copy_text("ozton-hub mcp".into());}
        ui.label("No network server or automatic gain deployment.");
    }
    fn replay_ui(&mut self,ctx:&eg::Context){
        let run=self.loaded.as_ref().unwrap();
        let old=self.session;
        eg::TopBottomPanel::top("replay_controls").show(ctx,|ui|{
            ui.horizontal_wrapped(|ui|{
                eg::ComboBox::from_id_salt("replay_session").selected_text(format!("Session {}",self.session+1)).show_ui(ui,|ui|{for i in 0..run.sessions.len(){ui.selectable_value(&mut self.session,i,format!("Session {}",i+1));}});
                self.replay.toolbar(ui);
            });
        });
        if old!=self.session{self.replay.reset();self.tuning=Default::default();}
        let session=&run.sessions[self.session];
        eg::SidePanel::right("replay_inspector").resizable(true).default_width(345.0).show(ctx,|ui|self.replay.inspector(ui,session,&run.reports[self.session]));
        eg::TopBottomPanel::bottom("timeline").resizable(true).default_height(210.0).show(ctx,|ui|self.replay.timeline(ui,session));
        eg::CentralPanel::default().frame(eg::Frame::NONE).show(ctx,|ui|{
            let rect=ui.available_rect_before_wrap();
            self.viewport=Some(rect);
            let response=ui.allocate_rect(rect,eg::Sense::click_and_drag());
            self.replay.camera_input(ui,&response,rect);
        });
    }
    fn render(&mut self){
        if let Some(rect)=self.viewport{
            self.refresh_geometry();
            if self.page==Page::Robot {
                self.replay.render(rect,&log::Session::default(),&self.effective,self.assets.as_ref(),true);
            }else if let Some(run)=self.loaded.as_ref(){self.replay.render(rect,&run.sessions[self.session],&self.effective,self.assets.as_ref(),false);}
        }
    }
}
pub fn value_ui(ui:&mut eg::Ui,value:&Value){
    let text=serde_json::to_string_pretty(value).unwrap_or_else(|_|"Invalid JSON".into());
    ui.horizontal(|ui|{if ui.small_button("Copy JSON").clicked(){ui.ctx().copy_text(text.clone());}});
    ui.add(eg::Label::new(eg::RichText::new(text).monospace()).wrap());
}
fn conf()->Conf{Conf{window_title:"Ozton Robot Hub".into(),window_width:1500,window_height:920,high_dpi:true,..Default::default()}}
#[macroquad::main(conf)]
async fn main(){
    let mut app=App::new();
    egui_macroquad::cfg(|ctx|{
        ctx.set_visuals(if app.prefs.light{eg::Visuals::light()}else{eg::Visuals::dark()});
        let mut style=(*ctx.style()).clone();style.spacing.item_spacing=eg::vec2(9.0,7.0);style.spacing.button_padding=eg::vec2(10.0,6.0);ctx.set_style(style);
    });
    loop{
        app.poll();app.poll_comparison();
        clear_background(Color::new(0.06,0.075,0.095,1.0));
        egui_macroquad::ui(|ctx|app.ui(ctx));
        app.render();
        set_default_camera();
        egui_macroquad::draw();
        next_frame().await;
    }
}
