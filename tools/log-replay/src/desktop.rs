//! Primary interactive application. No arguments required.
pub use ozton_hub::log;
mod layout;
mod models;
mod scene;
mod desktop_editor;
mod desktop_description;
mod desktop_replay;
mod desktop_tuning;
mod desktop_theme;
mod desktop_planner;
mod desktop_deploy;
use desktop_theme as theme;
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use ozton_hub::{project::{self,Project,Config},analysis};
use std::{path::{Path,PathBuf},fs,sync::mpsc};
use serde::{Serialize,Deserialize};
use serde_json::Value;

#[derive(Clone,Copy,PartialEq,Eq)]
enum Page{Home,Robot,Planner,Deploy,Runs,Replay,Analysis,Tuning,Settings}
impl Page{
    const ALL:[(Self,&'static str);9]=[(Self::Home,"Overview"),(Self::Robot,"Robot setup"),(Self::Planner,"Path planner"),(Self::Deploy,"Build & deploy"),(Self::Runs,"Run library"),(Self::Replay,"3D replay"),(Self::Analysis,"Diagnostics"),(Self::Tuning,"Calibration & tuning"),(Self::Settings,"Settings")];
}
#[derive(Default,Serialize,Deserialize)]
#[serde(default)]
struct Preferences{recent:Vec<PathBuf>,light:bool,last_project:Option<PathBuf>,accent:theme::Accent}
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
    deployment:desktop_deploy::Deployment,
    planner:desktop_planner::Planner,
    prefs:Preferences,page:Page,project:Option<Project>,manifest:Option<PathBuf>,dirty:bool,
    new_name:String,show_new:bool,pending_project:Option<PathBuf>,
    loaded:Option<Loaded>,loading:Option<mpsc::Receiver<Result<Loaded,String>>>,
    runs:Vec<PathBuf>,run_filter:String,session:usize,
    status:String,error:Option<String>,
    description:desktop_description::DescriptionEditor,
    editor:desktop_editor::Editor,replay:desktop_replay::Replay,tuning:desktop_tuning::Tuning,
    assets:Option<models::Assets>,assets_key:String,viewport:Option<eg::Rect>,
    effective:Config,diagnostic_filter:String,analysis_tab:usize,
    comparison:Option<Value>,comparing:Option<mpsc::Receiver<Result<Value,String>>>,
}
impl App{
    fn new()->Self{
        let prefs=fs::File::open(prefs_path()).ok().and_then(|f|serde_json::from_reader(f).ok()).unwrap_or_default();
        let mut app=Self{deployment:Default::default(),planner:Default::default(),prefs,page:Page::Home,project:None,manifest:None,dirty:false,new_name:"New robot".into(),show_new:false,pending_project:None,loaded:None,loading:None,runs:vec![],run_filter:String::new(),session:0,status:"Ready".into(),error:None,description:Default::default(),editor:Default::default(),replay:Default::default(),tuning:Default::default(),assets:None,assets_key:String::new(),viewport:None,effective:Config::default(),diagnostic_filter:String::new(),analysis_tab:0,comparison:None,comparing:None};
        // A stale recent project must never prevent launch.
        if let Some(path)=app.prefs.last_project.clone(){if path.is_file()||path.is_dir(){app.open_project(path);}else if path.parent().is_some_and(|p|p.join("Cargo.toml").is_file()){app.open_project(path);}}
        app
    }
    fn fail(&mut self,error:impl ToString){self.error=Some(error.to_string());}
    fn persist_preferences(&mut self){
        let p=prefs_path();
        if let Some(parent)=p.parent(){if let Err(e)=fs::create_dir_all(parent){self.fail(e);return;}}
        if let Err(e)=write_json(&p,&self.prefs){self.fail(e);}
    }
    fn open_project(&mut self,path:PathBuf){
        if self.description.has_changes(){self.fail("Save or reload the robot description before switching projects");return;}
        if self.deployment.busy(){self.fail("Wait for the current build or transfer to finish before switching projects");return;}
        let path=project::manifest_for(&path);
        if self.dirty{self.pending_project=Some(path);return;}
        match project::load(&path){
            Ok(p)=>{
                self.project=Some(p);self.manifest=Some(path.clone());self.deployment.set_root(path.parent());self.dirty=false;self.loaded=None;self.loading=None;self.comparison=None;self.comparing=None;self.session=0;self.replay.reset();self.tuning=Default::default();self.editor=Default::default();self.description.open(path.parent().unwrap_or(Path::new(".")));self.assets_key.clear();
                self.prefs.recent.retain(|v|v!=&path);self.prefs.recent.insert(0,path.clone());self.prefs.recent.truncate(12);self.prefs.last_project=Some(path);
                self.refresh_runs();self.persist_preferences();self.page=Page::Home;self.status="Project opened".into();
            }
            Err(e)=>self.fail(e),
        }
    }
    fn save(&mut self)->bool{
        let (Some(p),Some(path))=(&self.project,&self.manifest)else{return true;};
        match p.validate().and_then(|_|project::metadata_value(p,path)).and_then(|value|write_json(path,&value)){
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
        if self.page==Page::Replay {if let Some(s)=self.session(){cfg=cfg.for_session(s);}}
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
                ui.menu_button("FILE",|ui|{
                    if ui.button("New robot project…").clicked(){self.show_new=true;ui.close_menu();}
                    if ui.button("Open Rust project folder…").clicked(){if let Some(p)=rfd::FileDialog::new().pick_folder(){self.open_project(p);}ui.close_menu();}
                    if ui.add_enabled(self.project.is_some(),eg::Button::new("Save project")).clicked(){self.save();ui.close_menu();}
                    ui.separator();
                    if ui.button("Open log…").clicked(){if let Some(p)=open_dialog(&["log"]){self.load_run(p);}ui.close_menu();}
                    if ui.button("Import logs…").clicked(){self.import_dialog();ui.close_menu();}
                    if ui.add_enabled(self.loaded.is_some(),eg::Button::new("Export run report…")).clicked(){self.export_report();ui.close_menu();}
                });
                ui.menu_button("VIEW",|ui|{for(page,name)in Page::ALL{if ui.button(name).clicked(){self.page=page;ui.close_menu();}}});
                ui.menu_button("HELP",|ui|{ui.label("Right drag: orbit");ui.label("Middle drag: pan");ui.label("Scroll: zoom");ui.separator();ui.label("Agent interface: ozton-hub mcp");});
                ui.separator();ui.label(eg::RichText::new("OZTON // ROBOT HUB").size(23.0).color(theme::Palette::from_ui(ui).accent));
                ui.with_layout(eg::Layout::right_to_left(eg::Align::Center),|ui|{ui.label(self.project.as_ref().map(|p|p.name.as_str()).unwrap_or("No project"));if self.dirty{ui.colored_label(theme::Palette::from_ui(ui).yellow,"UNSAVED");}});
            });
        });
        eg::TopBottomPanel::bottom("status").show(ctx,|ui|{ui.horizontal(|ui|{if self.loading.is_some()||self.comparing.is_some(){ui.spinner();}ui.label(&self.status);ui.with_layout(eg::Layout::right_to_left(eg::Align::Center),|ui|{ui.small("Local workspace · no robot commands sent");});});});
        eg::SidePanel::left("navigation").resizable(true).default_width(226.0).min_width(175.0).show(ctx,|ui|{
            ui.add_space(12.0);theme::eyebrow(ui,"WORKSPACE");ui.add_space(6.0);
            for (page,name) in Page::ALL{if theme::tile(ui,name,self.page==page,false).clicked(){self.page=page;}}
            ui.separator();
            if let Some(path)=&self.manifest{ui.small(path.display().to_string());}
            if let Some(run)=&self.loaded{ui.add_space(8.0);theme::eyebrow(ui,"ACTIVE RUN");ui.label(run.path.file_name().unwrap_or_default().to_string_lossy());ui.label(format!("{} session(s)",run.sessions.len()));}
        });
        if self.page==Page::Home {
            eg::CentralPanel::default().frame(eg::Frame::NONE.inner_margin(eg::Margin::same(24))).show(ctx,|ui|self.home(ui));
        }else if self.page==Page::Planner{
            let cfg=self.project.as_ref().map(|p|p.scene.clone()).unwrap_or_default();
            self.planner.ui(ctx,&cfg);
        }else if self.page==Page::Replay && self.loaded.is_some(){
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
                        Page::Home=>{},
                        Page::Robot=>self.robot_ui(ui),
                        Page::Runs=>self.runs_ui(ui),
                        Page::Deploy=>{if self.description.has_changes(){ui.colored_label(theme::Palette::from_ui(ui).yellow,"Save the robot description before building.");}else{self.deployment.ui(ui);}}
                        Page::Replay if self.loaded.is_none()=>{ui.heading("Open a recorded run");ui.label("Select a .log from your run library or open one directly.");if ui.button("Open log…").clicked(){if let Some(p)=open_dialog(&["log"]){self.load_run(p);}}},
                        Page::Analysis=>self.analysis_ui(ui),
                        Page::Tuning=>{let run=self.loaded.as_ref().and_then(|r|r.sessions.get(self.session));let root=self.manifest.as_deref().and_then(|p|p.parent());self.tuning.ui(ui,run,root);},
                        Page::Settings=>self.settings_ui(ui,ctx),
                        _=>{}
                    }
                });
            });
        }
        if self.show_new{
            let mut open=true;let mut create=false;
            eg::Window::new("Create robot project").collapsible(false).resizable(false).open(&mut open).show(ctx,|ui|{
                ui.label("Robot name");ui.text_edit_singleline(&mut self.new_name);ui.label("Select an existing Rust application folder containing Cargo.toml. Optional ozton.json metadata is created without overwriting existing files.");
                if ui.add_enabled(!self.new_name.trim().is_empty()&&!self.dirty,eg::Button::new("Choose folder and create…")).clicked(){create=true;}
                if self.dirty{ui.label("Save the current project before creating another.");}
            });
            if create{if let Some(root)=rfd::FileDialog::new().pick_folder(){match project::init(&root,self.new_name.trim().into()){Ok(_)=>{self.open_project(root);self.page=Page::Robot;self.show_new=false;},Err(e)=>self.fail(e)}}}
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
        let p=theme::Palette::from_ui(ui);
        theme::eyebrow(ui,"V5RC // ROBOT ENGINEERING");
        ui.label(eg::RichText::new("OZTON").size(54.0).color(p.accent));
        ui.label(eg::RichText::new("ROBOT HUB").size(31.0).color(p.text));
        ui.label(eg::RichText::new("BUILD / CALIBRATE / COMPETE / REVIEW").size(15.0).color(p.dim));
        ui.add_space(12.0);
        let available=ui.available_size();
        let left=if available.x<720.0{available.x}else{(available.x*0.42).clamp(340.0,430.0)};
        ui.horizontal_top(|ui|{
            ui.allocate_ui_with_layout(eg::vec2(left,available.y),eg::Layout::top_down(eg::Align::Min),|ui|{
                eg::ScrollArea::vertical().auto_shrink([false,false]).show(ui,|ui|{
                    if theme::tile(ui,"New robot project",false,true).clicked(){self.show_new=true;}
                    if theme::tile(ui,"Open Rust project",false,true).clicked(){if let Some(path)=rfd::FileDialog::new().pick_folder(){self.open_project(path);}}
                    if theme::tile(ui,"Open recording",false,true).clicked(){if let Some(path)=open_dialog(&["log"]){self.load_run(path);}}
                    ui.add_space(8.0);
                    if self.project.is_some(){
                        if theme::tile(ui,"Configure robot",false,true).clicked(){self.page=Page::Robot;}
                        if theme::tile(ui,"Path planner",false,true).clicked(){self.page=Page::Planner;}
                        if theme::tile(ui,"Build & deploy",false,true).clicked(){self.page=Page::Deploy;}
                        if theme::tile(ui,"Run library",false,true).clicked(){self.page=Page::Runs;}
                        if theme::tile(ui,"Import recordings",false,false).clicked(){self.import_dialog();}
                    }
                    ui.separator();theme::eyebrow(ui,"RECENT PROJECTS");
                    if self.prefs.recent.is_empty(){ui.label(eg::RichText::new("No recent projects").color(p.dim));}
                    for path in self.prefs.recent.clone(){
                        let name=path.parent().and_then(|v|v.file_name()).unwrap_or_default().to_string_lossy().into_owned();
                        if theme::tile(ui,&name,false,false).on_hover_text(path.display().to_string()).clicked(){self.open_project(path);}
                    }
                });
            });
            if available.x>=720.0{
                ui.add_space(10.0);
                ui.vertical(|ui|{
                    theme::panel(ui).show(ui,|ui|{
                        theme::eyebrow(ui,"ACTIVE PROJECT");
                        if let Some(robot)=&self.project{
                            ui.label(eg::RichText::new(&robot.name).size(28.0));
                            ui.label(format!("{} RECORDINGS  /  {} RANGE MOUNTS",self.runs.len(),robot.scene.sensors.len()));
                            ui.label(eg::RichText::new(if robot.geometry_measured{"SURVEY VERIFIED"}else{"SURVEY NOT VERIFIED"}).color(if robot.geometry_measured{p.green}else{p.yellow}));
                        }else{ui.label(eg::RichText::new("NO PROJECT LOADED").size(23.0));ui.label(eg::RichText::new("Choose a project to begin.").color(p.dim));}
                    });
                    ui.add_space(10.0);theme::eyebrow(ui,"OVERRIDE / FIELD PREVIEW");
                    let size=eg::vec2(ui.available_width().max(100.0),ui.available_height().max(80.0));
                    let(rect,response)=ui.allocate_exact_size(size,eg::Sense::click_and_drag());
                    self.viewport=Some(rect);self.replay.camera_input(ui,&response,rect);
                    ui.painter().rect_stroke(rect,0.0,eg::Stroke::new(1.0,p.border),eg::StrokeKind::Inside);
                });
            }
        });
    }
    fn robot_ui(&mut self,ui:&mut eg::Ui){
        theme::section(ui,"Robot setup","Survey your robot and configure its hardware.");
        ui.horizontal(|ui|{if self.dirty{if theme::primary(ui,"Save project").clicked(){self.save();}}else if self.description.has_changes(){ui.label(eg::RichText::new("ROBOT DESCRIPTION UNSAVED").color(theme::Palette::from_ui(ui).yellow));}else{ui.label(eg::RichText::new("ALL CHANGES SAVED").color(theme::Palette::from_ui(ui).green));}});
        if self.description.active(){
            if self.deployment.busy(){ui.label("Finish the active build or transfer before editing hardware configuration.");return;}
            if let Some(robot)=self.description.ui(ui){if let Some(project)=&mut self.project{if let Err(e)=project::apply_description(project,&robot){self.fail(e);}else{self.assets_key.clear();self.status="Robot description saved; Rust regenerated".into();}}}
            if let Some(p)=&mut self.project{
                ui.collapsing("Field and visualization metadata",|ui|{if self.editor.metadata_ui(ui,p){self.dirty=true;}});
            }
        }else if self.project.is_some(){
            if ui.button("Create authoritative robot.ron").clicked(){if let (Some(root),Some(p))=(self.root().map(Path::to_path_buf),self.project.as_ref()){self.description.create(&root,p.name.clone());}}
            ui.small("Legacy project metadata remains available; create a measured RON description for Rust generation.");
            if let Some(project)=&mut self.project{if self.editor.ui(ui,project){self.dirty=true;}}
        }
        else{ui.label("Create or open a robot project to edit its configuration.");if ui.button("New project…").clicked(){self.show_new=true;}}
    }
    fn runs_ui(&mut self,ui:&mut eg::Ui){
        theme::section(ui,"Run library","Recorded sessions / local project storage");ui.horizontal(|ui|{if theme::primary(ui,"Import logs").clicked(){self.import_dialog();}if ui.button("Refresh").clicked(){self.refresh_runs();}ui.label("Filter");ui.text_edit_singleline(&mut self.run_filter);});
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
        theme::section(ui,"Diagnostics","Recorded evidence / match reconstruction");ui.horizontal(|ui|{if ui.button("Export JSON…").clicked(){self.export_report();}if ui.button("Compare recordings…").clicked(){self.compare_dialog();}});
        theme::tabs(ui,&mut self.analysis_tab,&["Overview","Timeline","Sensor health","Profiling","Raw summary","Compare"]);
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
            0=>{let p=theme::Palette::from_ui(ui);ui.horizontal_wrapped(|ui|{theme::metric(ui,"Duration",&format!("{:.3}s",report["duration_s"].as_f64().unwrap_or(0.0)),p.accent);theme::metric(ui,"Records",&report["decoded_rows"].to_string(),p.text);theme::metric(ui,"Warnings",&report["warnings"].to_string(),p.yellow);theme::metric(ui,"Errors",&report["errors"].to_string(),p.red);});for key in ["mode_intervals","routes","registration","build"]{ui.collapsing(key,|ui|{value_ui(ui,&report[key]);});}},
            1=>{ui.text_edit_singleline(&mut self.diagnostic_filter);let s=&run.sessions[self.session];let filter=self.diagnostic_filter.to_lowercase();for row in s.rows.iter().filter(|r|analysis::event(r)){let title=analysis::event_title(row);if title.to_lowercase().contains(&filter){ui.horizontal(|ui|{if ui.button(format!("{:.3}",row.time.unwrap_or(0.0))).clicked(){self.replay.t=row.time.unwrap_or(0.0);self.page=Page::Replay;}ui.label(title);});}}},
            2=>{for key in ["range_status_counts","distance_port_counts","localization_status_counts"]{ui.heading(key);value_ui(ui,&report[key]);}},
            3=>value_ui(ui,&report["profile_peak_by_stage"]),
            _=>value_ui(ui,report)
        }
    }
    fn settings_ui(&mut self,ui:&mut eg::Ui,ctx:&eg::Context){
        theme::section(ui,"Settings","Interface / appearance / agent integration");
        let mut changed=ui.checkbox(&mut self.prefs.light,"Light interface").changed();
        ui.label("ACCENT");
        ui.horizontal_wrapped(|ui|{for (accent,name) in theme::Accent::ALL{changed|=ui.selectable_value(&mut self.prefs.accent,accent,name).changed();}});
        if changed{theme::apply(ctx,self.prefs.light,self.prefs.accent);self.persist_preferences();}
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
                self.replay.render(rect,&log::Session::default(),&self.effective,self.assets.as_ref(),true,false);
            }else if self.page==Page::Home{self.replay.render(rect,&log::Session::default(),&self.effective,self.assets.as_ref(),false,true);}
            else if let Some(run)=self.loaded.as_ref(){self.replay.render(rect,&run.sessions[self.session],&self.effective,self.assets.as_ref(),false,false);}
        }
    }
}
pub fn value_ui(ui:&mut eg::Ui,value:&Value){
    let text=serde_json::to_string_pretty(value).unwrap_or_else(|_|"Invalid JSON".into());
    ui.horizontal(|ui|{if ui.small_button("Copy JSON").clicked(){ui.ctx().copy_text(text.clone());}});
    ui.add(eg::Label::new(eg::RichText::new(text).monospace()).wrap());
}
fn conf()->Conf{Conf{window_title:"Ozton Robot Hub".into(),window_width:1500,window_height:920,high_dpi:true,sample_count:4,..Default::default()}}
#[macroquad::main(conf)]
async fn main(){
    let mut app=App::new();
    egui_macroquad::cfg(|ctx|{
        theme::install_fonts(ctx);
        theme::apply(ctx,app.prefs.light,app.prefs.accent);
    });
    loop{
        app.poll();app.poll_comparison();app.deployment.poll();
        clear_background(theme::clear_color(app.prefs.light,app.prefs.accent));
        egui_macroquad::ui(|ctx|app.ui(ctx));
        app.render();
        set_default_camera();
        egui_macroquad::draw();
        next_frame().await;
    }
}
