//! Native design system based on the reference Vsim 2 visual language.
//! No website code, network resources, or third-party branding is loaded.
use egui_macroquad::egui as eg;
use eg::{Color32,RichText,Stroke,Vec2};
use serde::{Serialize,Deserialize};
#[derive(Clone,Copy,Debug,Default,PartialEq,Eq,Serialize,Deserialize)]
pub enum Accent{#[default]Override,Cyan,PushBack,HighStakes}
impl Accent{
    pub const ALL:[(Self,&'static str);4]=[(Self::Override,"Override / gold"),(Self::Cyan,"Classic / cyan"),(Self::PushBack,"Push Back / orange"),(Self::HighStakes,"High Stakes / lime")];
}
pub const fn rgb(hex:u32)->Color32{Color32::from_rgb((hex>>16)as u8,(hex>>8)as u8,hex as u8)}
#[derive(Clone,Copy)]
pub struct Palette{
    pub bg:Color32,pub panel:Color32,pub raised:Color32,pub border:Color32,pub border_hi:Color32,
    pub text:Color32,pub dim:Color32,pub dimmer:Color32,pub accent:Color32,
    pub yellow:Color32,pub red:Color32,pub blue:Color32,pub green:Color32,pub deep:Color32,
}
impl Palette{
    pub fn new(light:bool,accent:Accent)->Self{
        let a=match(light,accent){
            (false,Accent::Override)=>0xf5c518,(true,Accent::Override)=>0x7c6100,
            (false,Accent::Cyan)=>0x53cce9,(true,Accent::Cyan)=>0x076c85,
            (false,Accent::PushBack)=>0xf39a3b,(true,Accent::PushBack)=>0x9d5100,
            (false,Accent::HighStakes)=>0xbff03c,(true,Accent::HighStakes)=>0x506e01,
        };
        if light{Self{bg:rgb(0xe5e8ed),panel:rgb(0xfbfcfd),raised:rgb(0xedf0f4),border:rgb(0xbdc4ce),border_hi:rgb(0x323843),text:rgb(0x12151a),dim:rgb(0x515864),dimmer:rgb(0x727a87),accent:rgb(a),yellow:rgb(0x796103),red:rgb(0xc8111c),blue:rgb(0x0d50fb),green:rgb(0x1e732c),deep:rgb(0xd3d8e0)}}
        else{Self{bg:rgb(0x121317),panel:rgb(0x1b1d22),raised:rgb(0x22242a),border:rgb(0x3a3c43),border_hi:rgb(0x9a9ca4),text:rgb(0xececee),dim:rgb(0x8b8d95),dimmer:rgb(0x62646b),accent:rgb(a),yellow:rgb(0xebc328),red:rgb(0xe0414a),blue:rgb(0x4d7bf0),green:rgb(0x4fbf62),deep:rgb(0x0c0d10)}}
    }
    pub fn from_ui(ui:&eg::Ui)->Self{
        let v=ui.visuals();
        let mut p=Self::new(!v.dark_mode,Accent::Override);
        p.accent=v.hyperlink_color;p
    }
}
pub fn install_fonts(ctx:&eg::Context){
    let mut fonts=eg::FontDefinitions::default();
    // The project already contains the user-supplied TrueType copy.
    // Keep egui's default font stack as fallback for unsupported glyphs.
    let name="override-pixel".to_owned();
    fonts.font_data.insert(name.clone(),eg::FontData::from_static(include_bytes!("../assets/OverridePixel.ttf")).into());
    for family in [eg::FontFamily::Proportional,eg::FontFamily::Monospace]{
        fonts.families.entry(family).or_default().insert(0,name.clone());
    }
    ctx.set_fonts(fonts);
}
pub fn apply(ctx:&eg::Context,light:bool,accent:Accent){
    let p=Palette::new(light,accent);
    let mut style=(*ctx.style()).clone();
    let mut v=if light{eg::Visuals::light()}else{eg::Visuals::dark()};
    v.override_text_color=Some(p.text);
    v.panel_fill=p.bg;v.window_fill=p.panel;v.extreme_bg_color=p.deep;v.faint_bg_color=p.raised;
    v.code_bg_color=p.deep;v.hyperlink_color=p.accent;v.warn_fg_color=p.yellow;v.error_fg_color=p.red;
    v.window_stroke=Stroke::new(1.0,p.border);v.window_corner_radius=eg::CornerRadius::ZERO;
    v.menu_corner_radius=eg::CornerRadius::ZERO;
    v.selection.bg_fill=p.accent.gamma_multiply(0.23);v.selection.stroke=Stroke::new(1.0,p.accent);
    for (w,fill,line,fg) in [
        (&mut v.widgets.noninteractive,p.panel,p.border,p.dim),
        (&mut v.widgets.inactive,p.raised,p.border,p.text),
        (&mut v.widgets.hovered,p.panel,p.accent,p.text),
        (&mut v.widgets.active,p.deep,p.accent,p.accent),
        (&mut v.widgets.open,p.panel,p.accent,p.text),
    ]{
        w.bg_fill=fill;w.weak_bg_fill=fill;w.bg_stroke=Stroke::new(1.0,line);w.fg_stroke=Stroke::new(1.0,fg);w.corner_radius=eg::CornerRadius::ZERO;w.expansion=0.0;
    }
    style.visuals=v;
    style.spacing.item_spacing=Vec2::new(10.0,8.0);
    style.spacing.button_padding=Vec2::new(12.0,6.0);
    style.spacing.interact_size=Vec2::new(40.0,30.0);
    style.spacing.indent=18.0;style.spacing.slider_width=220.0;
    style.spacing.window_margin=eg::Margin::same(16);
    style.text_styles.insert(eg::TextStyle::Heading,eg::FontId::new(26.0,eg::FontFamily::Proportional));
    style.text_styles.insert(eg::TextStyle::Body,eg::FontId::new(16.0,eg::FontFamily::Proportional));
    style.text_styles.insert(eg::TextStyle::Button,eg::FontId::new(16.0,eg::FontFamily::Proportional));
    style.text_styles.insert(eg::TextStyle::Small,eg::FontId::new(12.0,eg::FontFamily::Proportional));
    style.text_styles.insert(eg::TextStyle::Monospace,eg::FontId::new(14.0,eg::FontFamily::Monospace));
    ctx.set_style(style);
}
pub fn panel(ui:&eg::Ui)->eg::Frame{
    let p=Palette::from_ui(ui);
    eg::Frame::NONE.fill(p.panel).stroke(Stroke::new(1.0,p.border)).inner_margin(eg::Margin::same(16))
}
pub fn eyebrow(ui:&mut eg::Ui,text:&str){
    let p=Palette::from_ui(ui);ui.label(RichText::new(text.to_uppercase()).size(13.0).color(p.accent));
}
pub fn section(ui:&mut eg::Ui,title:&str,sub:&str){
    let p=Palette::from_ui(ui);
    eyebrow(ui,"OZTON / ENGINEERING WORKSPACE");
    ui.label(RichText::new(title.to_uppercase()).size(30.0).color(p.text));
    if !sub.is_empty(){ui.label(RichText::new(sub).color(p.dim));}
    ui.add_space(5.0);ui.separator();ui.add_space(8.0);
}
/// Full-width arcade menu tile with a sharp border and a five-pixel accent rail.
pub fn tile(ui:&mut eg::Ui,text:&str,active:bool,large:bool)->eg::Response{
    let p=Palette::from_ui(ui);
    let height=if large{58.0}else{40.0};
    let (rect,r)=ui.allocate_exact_size(Vec2::new(ui.available_width().max(1.0),height),eg::Sense::click());
    if ui.is_rect_visible(rect){
        let highlighted=active||r.hovered()||r.has_focus();
        let painter=ui.painter();
        painter.rect_filled(rect,0.0,if highlighted{p.panel}else{p.raised});
        painter.rect_stroke(rect,0.0,Stroke::new(1.0,if highlighted{p.accent}else{p.border}),eg::StrokeKind::Inside);
        if highlighted{painter.rect_filled(eg::Rect::from_min_size(rect.min,Vec2::new(5.0,height)),0.0,p.accent);}
        painter.rect_filled(eg::Rect::from_min_max(rect.min+Vec2::new(2.0,2.0),eg::pos2(rect.max.x-2.0,rect.min.y+4.0)),0.0,p.text.gamma_multiply(0.06));
        let clipped=painter.with_clip_rect(rect.shrink2(Vec2::new(9.0,0.0)));
        clipped.text(eg::pos2(rect.left()+if highlighted{23.0}else{17.0},rect.center().y),eg::Align2::LEFT_CENTER,text.to_uppercase(),eg::FontId::proportional(if large{24.0}else{15.0}),if active{p.accent}else{p.text});
    }
    r
}
pub fn primary(ui:&mut eg::Ui,label:&str)->eg::Response{
    let p=Palette::from_ui(ui);let ink=if ui.visuals().dark_mode{rgb(0x121317)}else{Color32::WHITE};
    ui.add(eg::Button::new(RichText::new(label.to_uppercase()).color(ink)).fill(p.accent).stroke(Stroke::new(1.0,p.accent)).min_size(Vec2::new(100.0,34.0)))
}
pub fn tabs(ui:&mut eg::Ui,selected:&mut usize,names:&[&str])->bool{
    let p=Palette::from_ui(ui);let mut changed=false;
    ui.horizontal_wrapped(|ui|{
        for(i,name)in names.iter().enumerate(){
            let r=ui.add(eg::Button::new(RichText::new(name.to_uppercase()).color(if *selected==i{p.accent}else{p.dim})).frame(false));
            if *selected==i{let b=r.rect.bottom();ui.painter().line_segment([eg::pos2(r.rect.left(),b),eg::pos2(r.rect.right(),b)],Stroke::new(3.0,p.accent));}
            if r.clicked()&&*selected!=i{*selected=i;changed=true;}
        }
    });changed
}
pub fn metric(ui:&mut eg::Ui,label:&str,value:&str,color:Color32){
    panel(ui).show(ui,|ui|{ui.set_min_width(105.0);ui.label(RichText::new(label.to_uppercase()).size(12.0).color(Palette::from_ui(ui).dim));ui.label(RichText::new(value).size(29.0).color(color));});
}
pub fn clear_color(light:bool,accent:Accent)->macroquad::prelude::Color{
    let c=Palette::new(light,accent).deep;
    macroquad::prelude::Color::from_rgba(c.r(),c.g(),c.b(),255)
}
