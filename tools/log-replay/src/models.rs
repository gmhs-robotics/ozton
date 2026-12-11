//! Native, offline geometry loading. No Vsim runtime or physics dependency.
use macroquad::prelude::*;
use std::{collections::BTreeMap, path::Path};

pub struct Model { parts: BTreeMap<String, Vec<Part>> }
struct Part { mesh: Mesh, material: String }
impl Model {
    pub fn load(path: &Path) -> Result<Self,String> {
        let gltf = gltf::Gltf::open(path).map_err(|e|format!("{}: {e}",path.display()))?;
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
                let color = tint.filter(|_|matches!(part.material.as_str(),"goal"|"alliance"|"perimeter"|"pin"|"cup"));
                for vertex in &mut vertices {
                    vertex.position=transform.transform_point3(vertex.position);
                    if let Some(c)=color {
                        // Keep precomputed directional shading.
                        let factor=vertex.color[0] as f32/255.0;
                        vertex.color=[(c.r*factor*255.0) as u8,(c.g*factor*255.0) as u8,(c.b*factor*255.0) as u8,255];
                    }
                }
                meshes.push(Mesh{vertices,indices:part.mesh.indices.clone(),texture:None});
            }
        }
        meshes
    }
    pub fn draw(&self, transform:Mat4) {
        for parts in self.parts.values() {
            for part in parts {
                let mut vertices=part.mesh.vertices.clone();
                for vertex in &mut vertices {vertex.position=transform.transform_point3(vertex.position);}
                draw_mesh(&Mesh{vertices,indices:part.mesh.indices.clone(),texture:None});
            }
        }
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
                "tagLight"|"tape"=>Color::new(0.91,0.91,0.91,1.0),
                "tapeRed"=>RED,"tapeBlue"=>BLUE,
                "steel"|"mount"=>Color::new(0.61,0.64,0.68,1.0),
                "clear"=>Color::new(0.65,0.82,0.9,0.55),
                _=>Color::new(r,g,b,a),
            };
            let light=vec3(-0.4,1.0,0.6).normalize();
            let normal_transform=transform.inverse().transpose();
            let supplied_normals=reader.read_normals().map(|normals| normals.map(|n|
                normal_transform.transform_vector3(Vec3::from_array(n)).normalize_or_zero()).collect::<Vec<_>>());
            // Macroquad batches with u16 indices; small chunks also fit its default geometry buffers.
            for chunk in indices.chunks(1500) {
                let mut vertices=Vec::with_capacity(chunk.len());
                for tri in chunk.chunks_exact(3){
                    let ix=[tri[0] as usize,tri[1] as usize,tri[2] as usize];
                    let [Some(&a),Some(&b),Some(&c)]=[positions.get(ix[0]),positions.get(ix[1]),positions.get(ix[2])] else {return Err("GLB index outside POSITION".into());};
                    let face=(b-a).cross(c-a).normalize_or_zero();
                    for (p,index) in [a,b,c].into_iter().zip(ix) {
                        let normal=supplied_normals.as_ref().and_then(|v|v.get(index)).copied().unwrap_or(face);
                        let shade=0.42+0.58*normal.dot(light).max(0.0);
                        let color=Color::new(base.r*shade,base.g*shade,base.b*shade,base.a);
                        vertices.push(Vertex::new2(p,Vec2::ZERO,color));
                    }
                }
                let indices=(0..vertices.len() as u16).collect();
                output.push(Part{mesh:Mesh{vertices,indices,texture:None},material:name.clone()});
            }
        }
    }
    for child in node.children(){walk(child,transform,bytes,output)?;}
    Ok(())
}

pub struct Assets {
    pub field: Vec<Mesh>,
    pub robot: Option<Model>,
}
impl Assets {
    pub fn load(dir:&Path, robot:Option<&str>, width:f32,length:f32,goals:bool,initial_objects:bool)->Result<Self,String>{
        let field=Model::load(&dir.join("field.glb"))?;
        let game=if goals {Some(Model::load(&dir.join("override.glb"))?)} else {None};
        let mut meshes=Vec::new();
        let tr=|x,y,z|Mat4::from_translation(vec3(x,y,z));
        let scale=Mat4::from_scale(vec3(width/3.5664,1.0,length/3.5664));
        let steel=Color::new(0.63,0.65,0.68,1.0);
        let tile=Color::new(0.31,0.32,0.34,1.0);
        if !field.has("perimeter")||!field.has("tile"){return Err("Missing perimeter or tile component".into());}
        meshes.extend(field.instance(Some("perimeter"),scale,Some(steel)));
        for x in 0..6 {for y in 0..6 {
            let center=tr((x as f32+0.5)*width/6.0-width/2.0,-0.016,(y as f32+0.5)*length/6.0-length/2.0);
            let size=Mat4::from_scale(vec3(width/(6.0*0.618),1.0,length/(6.0*0.618)));
            meshes.extend(field.instance(Some("tile"),center*size,Some(tile)));
        }}
        if let Some(game)=game{
            let yellow=Color::new(0.96,0.76,0.13,1.0);
            let goals=[(-0.5981,1.1961,"goal_short",yellow),(0.5981,1.1961,"goal_alliance",BLUE),
                (-1.1961,0.5981,"goal_short",yellow),(1.1961,0.5981,"goal_alliance",BLUE),
                (0.0,0.0,"goal_tall",yellow),(-1.1961,-0.5981,"goal_alliance",RED),
                (1.1961,-0.5981,"goal_short",yellow),(-0.5981,-1.1961,"goal_alliance",RED),
                (0.5981,-1.1961,"goal_short",yellow)];
            for (x,y,root,c) in goals {meshes.extend(game.instance(Some(root),tr(x,0.0,-y),Some(c)));}
            // The nominal tape asset's red/blue stations run along the X axis;
            // rotate into Ozton's +Y-forward alliance convention.
            meshes.extend(game.instance(Some("tape"),tr(0.0,0.003,0.0)*Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2),None));
            // Nominal display only: scoring objects are not tracked by robot logs.
            if initial_objects {
                for (x,y) in [(1.1961,1.1961),(0.5981,0.5981),(-1.1961,-1.1961),(-0.5981,-0.5981),
                    (-0.5981,0.0),(0.5981,0.0),(0.0,0.5981),(0.0,-0.5981)] {
                    let c=if y>=0.0{BLUE}else{RED};
                    meshes.extend(game.instance(Some("pin_half"),tr(x,0.005,-y),Some(c)));
                    meshes.extend(game.instance(Some("pin_half"),tr(x,0.092,-y),Some(yellow)));
                }
            }
            for side in [-1.0f32,1.0] {for along in [-1.0f32,1.0] {
                let transform=tr(side*(width/2.0-0.0475),0.0,along*(length/2.0-0.2906))
                    *Mat4::from_rotation_y(side*std::f32::consts::FRAC_PI_2);
                meshes.extend(game.instance(Some("loader_body"),transform,Some(if along<0.0{BLUE}else{RED})));
                meshes.extend(game.instance(Some("loader_rail"),transform,None));
            }}
        }
        let robot=robot.map(|name|Model::load(&dir.join(name))).transpose()?;
        Ok(Self {field:meshes,robot})
    }
    pub fn draw_field(&self){for mesh in &self.field{draw_mesh(mesh);}}
}
