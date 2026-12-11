//! Native, offline geometry loading. No Vsim runtime or physics dependency.
use macroquad::prelude::*;
use std::{collections::BTreeMap, path::Path};

pub struct Model { parts: BTreeMap<String, Vec<Part>> }
struct Part { mesh: Mesh, normals: Vec<Vec3>, base: Color, material: String }
impl Model {
    pub fn load(path: &Path) -> Result<Self,String> {
        let gltf = gltf::Gltf::open(path).map_err(|e|format!("{}: {e}",path.display()))?;
        Self::parse(gltf)
    }
    fn bundled(bytes:&[u8])->Result<Self,String>{
        Self::parse(gltf::Gltf::from_slice(bytes).map_err(|e|e.to_string())?)
    }
    fn parse(gltf:gltf::Gltf)->Result<Self,String>{
        let bytes = gltf.blob.as_deref().ok_or("Expected embedded GLB buffer")?;
        let scene = gltf.default_scene().or_else(||gltf.scenes().next()).ok_or("No glTF scene")?;
        let mut parts = BTreeMap::new();
        for root in scene.nodes() {
            let name = root.name().unwrap_or("unnamed").to_owned();
            let group = parts.entry(name).or_insert_with(Vec::new);
            walk(root, Mat4::IDENTITY, bytes, group)?;
        }
        Ok(Self { parts })
    }
    pub fn has(&self,name:&str)->bool {self.parts.contains_key(name)}
    pub fn instance(&self, root: Option<&str>, transform: Mat4, tint: Option<Color>) -> Vec<Mesh> {
        let mut meshes = Vec::new();
        for (name, parts) in &self.parts {
            if root.is_some_and(|v|v!=name) {continue;}
            for part in parts {
                let mut vertices=part.mesh.vertices.clone();
                let base=tint.filter(|_|matches!(part.material.as_str(),"goal"|"alliance"|"perimeter"|"pin"|"cup"|"toggle")).unwrap_or(part.base);
                let light=vec3(-0.4,1.0,0.6).normalize();
                let normal_transform=transform.inverse().transpose();
                for (vertex,normal) in vertices.iter_mut().zip(&part.normals) {
                    vertex.position=transform.transform_point3(vertex.position);
                    let n=normal_transform.transform_vector3(*normal).normalize_or_zero();
                    let shade=0.65+0.35*n.dot(light).max(0.0);
                    let color=Color::new(base.r*shade,base.g*shade,base.b*shade,base.a);
                    *vertex=Vertex::new2(vertex.position,Vec2::ZERO,color);
                }
                let mut indices=part.mesh.indices.clone();
                if transform.determinant()<0.0 {for tri in indices.chunks_exact_mut(3){tri.swap(1,2);}}
                meshes.push(Mesh{vertices,indices,texture:None});
            }
        }
        meshes
    }
}
fn walk(node:gltf::Node<'_>, parent:Mat4, bytes:&[u8], output:&mut Vec<Part>)->Result<(),String>{
    let local=Mat4::from_cols_array_2d(&node.transform().matrix());
    let transform=parent*local;
    if let Some(mesh)=node.mesh(){
        for primitive in mesh.primitives(){
            if primitive.mode()!=gltf::mesh::Mode::Triangles {continue;}
            let reader=primitive.reader(|buffer| (buffer.index()==0).then_some(bytes));
            let positions:Vec<Vec3>=reader.read_positions().ok_or("GLB needs floating-point POSITION attributes")?
                .map(|p|transform.transform_point3(Vec3::from_array(p))).collect();
            let indices:Vec<u32>=reader.read_indices().map_or_else(||(0..positions.len() as u32).collect(),|v|v.into_u32().collect());
            let mat=primitive.material();
            let name=mat.name().unwrap_or("").to_owned();
            let [r,g,b,a]=mat.pbr_metallic_roughness().base_color_factor();
            let base=match name.as_str() {
                "tagDark"=>Color::new(0.05,0.06,0.07,1.0),
                "tagLight"=>rgb(16053492),"tape"=>rgb(15856113),
                "tapeRed"=>rgb(13707826),"tapeBlue"=>rgb(2907094),
                "goal"=>rgb(3158584),"mount"=>rgb(2763568),"steel"=>rgb(12830671),
                
                "clear"=>Color::new(0.65,0.82,0.9,0.55),
                _=>Color::new(r,g,b,a),
            };
            let normal_transform=transform.inverse().transpose();
            let supplied_normals=reader.read_normals().map(|normals| normals.map(|n|
                normal_transform.transform_vector3(Vec3::from_array(n)).normalize_or_zero()).collect::<Vec<_>>());
            // Macroquad batches with u16 indices; small chunks also fit its default geometry buffers.
            for chunk in indices.chunks(1500) {
                let mut vertices=Vec::with_capacity(chunk.len());
                let mut normals=Vec::with_capacity(chunk.len());
                for tri in chunk.chunks_exact(3){
                    let ix=[tri[0] as usize,tri[1] as usize,tri[2] as usize];
                    let [Some(&a),Some(&b),Some(&c)]=[positions.get(ix[0]),positions.get(ix[1]),positions.get(ix[2])] else {return Err("GLB index outside POSITION".into());};
                    let face=(b-a).cross(c-a).normalize_or_zero();
                    for (p,index) in [a,b,c].into_iter().zip(ix) {
                        let normal=supplied_normals.as_ref().and_then(|v|v.get(index)).copied().unwrap_or(face);
                        normals.push(normal);
                        vertices.push(Vertex::new2(p,Vec2::ZERO,base));
                    }
                }
                let indices=(0..vertices.len() as u16).collect();
                output.push(Part{mesh:Mesh{vertices,indices,texture:None},normals,base,material:name.clone()});
            }
        }
    }
    for child in node.children(){walk(child,transform,bytes,output)?;}
    Ok(())
}

fn rgb(hex:u32)->Color {Color::new(((hex>>16)&255) as f32/255.0,((hex>>8)&255) as f32/255.0,(hex&255) as f32/255.0,1.0)}

pub struct Assets {
    pub field: Vec<Mesh>,
    pub pieces: Vec<Mesh>,
    pub goal_pins: Vec<Mesh>,
    width:f32,length:f32,
}
impl Assets {
    pub fn load(dir:&Path, width:f32,length:f32,goals:bool,_initial_objects:bool)->Result<Self,String>{
        let field=Model::load(&dir.join("field.glb"))?;
        let game=if goals {Some(Model::load(&dir.join("override.glb"))?)} else {None};
        Self::assemble(field,game,width,length)
    }
    pub fn bundled(width:f32,length:f32,goals:bool)->Result<Self,String>{
        let field=Model::bundled(include_bytes!("../models/field.glb"))?;
        let game=if goals{Some(Model::bundled(include_bytes!("../models/override.glb"))?)}else{None};
        Self::assemble(field,game,width,length)
    }
    fn assemble(field:Model,game:Option<Model>,width:f32,length:f32)->Result<Self,String>{
        let mut meshes=Vec::new();
        let mut pieces=Vec::new();
        let mut goal_pins=Vec::new();
        let tr=|x,y,z|Mat4::from_translation(vec3(x,y,z));
        let scale=Mat4::from_scale(vec3(width/3.5668,1.0,length/3.5668));
        let tile=rgb(3618877);
        let red=rgb(13707826); let blue=rgb(2907094); let neutral=rgb(3158584);
        if !field.has("perimeter")||!field.has("tile"){return Err("Missing perimeter or tile component".into());}
        // Draw clean opaque perimeter panels separately from the game-object mesh.
        for x in 0..6 {for y in 0..6 {
            let center=tr((x as f32-2.5)*0.598058,0.000711,(y as f32-2.5)*0.598058);
            meshes.extend(field.instance(Some("tile"),scale*center*Mat4::from_rotation_x(std::f32::consts::PI),Some(tile)));
        }}
        if let Some(game)=game{
            let yellow=rgb(15779114);
            let goals=[(-0.5981,1.1961,"goal_short",neutral),(0.5981,1.1961,"goal_alliance",blue),
                (-1.1961,0.5981,"goal_short",neutral),(1.1961,0.5981,"goal_alliance",blue),
                (0.0,0.0,"goal_tall",neutral),(-1.1961,-0.5981,"goal_alliance",red),
                (1.1961,-0.5981,"goal_short",neutral),(-0.5981,-1.1961,"goal_alliance",red),
                (0.5981,-1.1961,"goal_short",neutral)];
            for (x,y,root,c) in goals {meshes.extend(game.instance(Some(root),tr(x,0.0,-y),if root=="goal_alliance"{Some(c)}else{None}));}
            // Exported tape already shares the field's X/Z orientation.
            meshes.extend(game.instance(Some("tape"),tr(0.0,0.0015,0.0),None));
            // Use actual separately modeled upper/lower halves. Match and Skills
            // share all loose objects; Skills starts with empty goals.
            let pin_meshes=|pose:Mat4,lower:u32,upper:u32| {
                let mut out=field.instance(Some("pin_lower"),pose,Some(rgb(lower)));
                out.extend(field.instance(Some("pin_upper"),pose,Some(rgb(upper))));
                out
            };
            for pin in crate::layout::PINS {
                let q=Quat::from_xyzw(pin.q[0],pin.q[1],pin.q[2],pin.q[3]).normalize();
                let height=if pin.goal {
                    if pin.x==0.0&&pin.z==0.0 {0.2227} else {0.1465}
                } else {0.0395};
                let pose=tr(pin.x,height,pin.z)*Mat4::from_quat(q);
                let target=if pin.goal{&mut goal_pins}else{&mut pieces};
                target.extend(pin_meshes(pose,pin.lower,pin.upper));
            }
            for cup in crate::layout::CUPS {
                let pose=tr(cup.x,0.0825,cup.z)*Mat4::from_rotation_y(cup.yaw);
                let mut clear=rgb(crate::layout::CLEAR);clear.a=0.50;
                let grey=rgb(crate::layout::GREY);
                let (lower,upper)=if cup.flipped{(clear,grey)}else{(grey,clear)};
                pieces.extend(field.instance(Some("cup_lower"),pose,Some(lower)));
                pieces.extend(field.instance(Some("cup_upper"),pose,Some(upper)));
                if let Some((lower,upper))=cup.nested{
                    pieces.extend(pin_meshes(pose*tr(0.0,0.085,0.0),lower,upper));
                }
            }
            for (x,z,yaw) in [(0.0,-1.815,0.0),(0.0,1.815,0.0),(1.815,0.0,std::f32::consts::FRAC_PI_2),(-1.815,0.0,std::f32::consts::FRAC_PI_2)] {
                let transform=tr(x,0.3176,z)*Mat4::from_rotation_y(yaw);
                meshes.extend(game.instance(Some("toggle_mount"),transform,None));
                meshes.extend(game.instance(Some("toggle_bar"),transform,Some(yellow)));
            }
            for side in [-1.0f32,1.0] {for along in [-1.0f32,1.0] {
                let transform=tr(side*1.7342,0.0,along*1.4926)
                    *Mat4::from_rotation_y(side*std::f32::consts::FRAC_PI_2);
                meshes.extend(game.instance(Some("loader_body"),transform,Some(if side<0.0{red}else{blue})));
                meshes.extend(game.instance(Some("loader_rail"),transform,None));
            }}
        }
        Ok(Self {field:meshes,pieces,goal_pins,width,length})
    }
    pub fn draw_field(&self,layout:crate::scene::FieldLayout){
        solid_perimeter(self.width,self.length);
        for mesh in &self.field{draw_mesh(mesh);}
        if layout!=crate::scene::FieldLayout::Empty {for mesh in &self.pieces{draw_mesh(mesh);}}
        if layout==crate::scene::FieldLayout::Match {for mesh in &self.goal_pins{draw_mesh(mesh);}}
    }
}

/** Four opaque panels and separate extruded rails; no duplicated or coplanar triangle layers.
    Interior dimensions remain the surveyed playing area, total wall height 293 mm. */
fn solid_perimeter(width:f32,length:f32){
    let thickness=0.0508;
    let h=0.293;
    let panel=rgb(0xa6a9b0);let frame=rgb(0xc3c6ce);let dark=rgb(0x777c85);
    for side in [-1.0,1.0]{
        let x=side*(width/2.0+thickness/2.0);let z=side*(length/2.0+thickness/2.0);
        // Each straight panel ends where the perpendicular side begins.
        draw_cube(vec3(x,h/2.0,0.0),vec3(thickness,h,length),None,panel);
        draw_cube(vec3(0.0,h/2.0,z),vec3(width+2.0*thickness,h,thickness),None,panel);
        for y in [0.022,h-0.022]{
            draw_cube(vec3(x,y,0.0),vec3(thickness+0.006,0.036,length-0.004),None,frame);
            draw_cube(vec3(0.0,y,z),vec3(width+2.0*thickness+0.006,0.036,thickness+0.006),None,frame);
        }
        for i in 1..4{
            let a=length*(i as f32/4.0-0.5);
            let b=width*(i as f32/4.0-0.5);
            draw_cube(vec3(x,h/2.0,a),vec3(thickness+0.008,h-0.080,0.024),None,dark);
            draw_cube(vec3(b,h/2.0,z),vec3(0.024,h-0.080,thickness+0.008),None,dark);
        }
    }
    for sx in [-1.0,1.0]{for sz in [-1.0,1.0]{
        draw_cube(vec3(sx*(width/2.0+thickness/2.0),h/2.0,sz*(length/2.0+thickness/2.0)),vec3(thickness+0.010,h+0.002,thickness+0.010),None,frame);
    }}
}
