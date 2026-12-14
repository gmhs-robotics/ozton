//! Triangle meshes in metres. STL has no unit metadata, so the caller supplies scale.
use std::{fs,path::Path};
use base64::{Engine,engine::general_purpose::STANDARD};
use ozton_sim_core::ColliderShape;
use crate::{ImportError,math::*};

#[derive(Debug,Clone)]
pub struct TriangleMesh{
    pub name:String,
    pub vertices:Vec<V>,
    pub triangles:Vec<[u32;3]>,
    pub transform:Matrix,
}
#[derive(Clone,Copy,Debug)]
pub struct Bounds{pub min:V,pub max:V}
impl Bounds{
    pub fn from_points(mut points:impl Iterator<Item=V>)->Option<Self>{
        let first=points.next()?;
        let mut bounds=Self{min:first,max:first};
        for p in points{for (i,x) in p.into_iter().enumerate(){bounds.min[i]=bounds.min[i].min(x);bounds.max[i]=bounds.max[i].max(x);}}
        Some(bounds)
    }
    pub fn center(self)->V{scale(add(self.min,self.max),0.5)}
    pub fn size(self)->V{sub(self.max,self.min)}
    pub(crate) fn corners(self)->impl Iterator<Item=V>{
        (0..8).map(move|mask|std::array::from_fn(|i|if mask&(1<<i)==0{self.min[i]}else{self.max[i]}))
    }
}
fn invalid(s:&str)->ImportError{ImportError::Invalid(format!("mesh: {s}"))}
impl TriangleMesh{
    pub fn aabb(&self)->Option<Bounds>{Bounds::from_points(self.vertices.iter().copied())}
    /// Fit boxes along a sample of face normals and edge directions, retaining
    /// the smallest enclosing volume. The returned frame includes the box center.
    pub fn obb(&self)->Option<(Matrix,V)>{
        let mut best=self.aabb()?;
        let mut axes=ID;
        let volume=|b:Bounds|b.size().into_iter().product::<f64>();
        for tri in self.triangles.iter().step_by(self.triangles.len().div_ceil(24).max(1)){
            let [a,b,c]=tri.map(|i|self.vertices[i as usize]);
            let x=unit(sub(b,a));
            let normal=cross(x,sub(c,a));
            if norm(normal)<1e-12{continue}
            let z=unit(normal);
            let candidate=frame(x,cross(z,x),z,[0.;3]);
            let inv=inverse(candidate);
            let bounds=Bounds::from_points(self.vertices.iter().map(|p|rot(inv,*p)))?;
            if volume(bounds)<volume(best){best=bounds;axes=candidate;}
        }
        Some((mul(axes,translate(best.center())),scale(best.size(),0.5)))
    }
    /// Support points for 26 directions preserve axis extrema while bounding cost.
    pub fn convex_points(&self)->ColliderShape{
        let mut points_m=Vec::new();
        for n in 0..27{
            let d=[n%3,n/3%3,n/9].map(|i|i as f64-1.);
            if n!=13 && let Some(p)=self.vertices.iter().max_by(|a,b|dot(**a,d).total_cmp(&dot(**b,d))) && !points_m.contains(p){points_m.push(*p);}
        }
        ColliderShape::ConvexPoints{points_m}
    }
    pub(crate) fn volume(&self)->f64{
        self.triangles.iter().map(|t|{let [a,b,c]=t.map(|i|self.vertices[i as usize]);dot(a,cross(b,c))}).sum::<f64>().abs()/6.
    }
}

pub fn load_stl(path:&Path,metres_per_unit:f64)->Result<TriangleMesh,ImportError>{
    let mut mesh=parse_stl(&fs::read(path)?,metres_per_unit)?;
    mesh.name=path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    Ok(mesh)
}
pub fn parse_stl(bytes:&[u8],metres_per_unit:f64)->Result<TriangleMesh,ImportError>{
    if !metres_per_unit.is_finite() || metres_per_unit<=0.{return Err(invalid("invalid scale"))}
    let mut vertices=vec![];
    let count=bytes.get(80..84).map(|s|u32::from_le_bytes(s.try_into().unwrap()) as u64);
    if count.is_some_and(|n|84+50*n==bytes.len() as u64){
        for face in bytes[84..].chunks_exact(50){
            for vertex in face[12..48].chunks_exact(12){
                vertices.push(std::array::from_fn(|i|f32::from_le_bytes(vertex[4*i..4*i+4].try_into().unwrap()) as f64));
            }
        }
    }else{
        let text=std::str::from_utf8(bytes).map_err(|_|invalid("truncated binary STL"))?;
        for line in text.lines(){
            let mut words=line.split_whitespace();
            if words.next()!=Some("vertex"){continue}
            let mut v=[0.;3];
            for x in &mut v{*x=words.next().and_then(|s|s.parse().ok()).ok_or_else(||invalid("invalid STL vertex"))?;}
            vertices.push(v);
        }
    }
    if vertices.is_empty() || vertices.len()%3!=0{return Err(invalid("incomplete STL triangles"))}
    for p in &mut vertices{*p=scale(*p,metres_per_unit);if !p.iter().all(|x|x.is_finite()){return Err(invalid("nonfinite vertex"))}}
    let triangles=(0..vertices.len() as u32).step_by(3).map(|i|[i,i+1,i+2]).collect();
    Ok(TriangleMesh{name:String::new(),vertices,triangles,transform:ID})
}

pub fn load_gltf(path:&Path)->Result<Vec<TriangleMesh>,ImportError>{
    decode_gltf(&fs::read(path)?,path.parent())
}
pub(crate) fn decode_gltf(bytes:&[u8],dir:Option<&Path>)->Result<Vec<TriangleMesh>,ImportError>{
    use gltf::buffer::Source;
    let mut doc=gltf::Gltf::from_slice(bytes).map_err(|e|invalid(&e.to_string()))?;
    let mut buffers=Vec::new();
    for buffer in doc.document.buffers(){
        let data=match buffer.source(){
            Source::Bin=>doc.blob.take().ok_or_else(||invalid("missing GLB buffer"))?,
            Source::Uri(uri) if uri.starts_with("data:")=>{
                let (_,encoded)=uri.split_once(";base64,").ok_or_else(||invalid("expected base64 buffer"))?;
                STANDARD.decode(encoded).map_err(|_|invalid("invalid base64"))?
            }
            Source::Uri(uri)=>{
                let root=dir.ok_or_else(||invalid("external buffer requires a local file"))?.canonicalize()?;
                let path=root.join(uri).canonicalize()?;
                if !path.starts_with(root){return Err(invalid("buffer outside glTF directory"))}
                fs::read(path)?
            }
        };
        if data.len()<buffer.length(){return Err(invalid("truncated buffer"))}
        buffers.push(data);
    }
    for view in doc.views(){
        let len=buffers[view.buffer().index()].len();
        if view.offset()>len || view.length()>len-view.offset(){return Err(invalid("invalid buffer view"))}
    }
    let mut meshes=Vec::new();
    let mut stack=Vec::new();
    if let Some(scene)=doc.default_scene().or_else(||doc.scenes().next()){
        stack.extend(scene.nodes().map(|node|(node,ID)));
    }else{
        let children:std::collections::HashSet<_>=doc.nodes().flat_map(|n|n.children().map(|c|c.index())).collect();
        stack.extend(doc.nodes().filter(|n|!children.contains(&n.index())).map(|node|(node,ID)));
    }
    let mut seen=std::collections::HashSet::new();
    while let Some((node,parent))=stack.pop(){
        if !seen.insert(node.index()){return Err(invalid("cyclic or shared glTF node"))}
        let m=node.transform().matrix();
        let transform=mul(parent,std::array::from_fn(|i|m[i%4][i/4] as f64));
        stack.extend(node.children().map(|child|(child,transform)));
        let Some(mesh)=node.mesh() else{continue};
        let name=node.name().or(mesh.name()).map(str::to_owned).unwrap_or_else(||format!("node_{}",node.index()));
        let mut vertices=vec![];
        let mut triangles=vec![];
        for prim in mesh.primitives(){
            use gltf::mesh::Mode;
            if !matches!(prim.mode(),Mode::Triangles|Mode::TriangleStrip|Mode::TriangleFan){continue}
            let reader=prim.reader(|b|Some(&buffers[b.index()]));
            let base=vertices.len() as u32;
            let positions=reader.read_positions().ok_or_else(||invalid("missing positions"))?;
            let count=positions.len() as u32;
            let indices:Vec<_>=reader.read_indices().map(|r|r.into_u32().collect()).unwrap_or_else(||(0..count).collect());
            if indices.iter().any(|i|*i>=count){return Err(invalid("index out of bounds"))}
            vertices.extend(positions.map(|v|v.map(f64::from)));
            let step=if prim.mode()==Mode::Triangles{3}else{1};
            for i in (2..indices.len()).step_by(step){
                let a=if prim.mode()==Mode::TriangleFan{0}else{i-2};
                let mut tri=[indices[a],indices[i-1],indices[i]].map(|j|j+base);
                if prim.mode()==Mode::TriangleStrip && i%2==1{tri.swap(0,1);}
                triangles.push(tri);
            }
        }
        if vertices.iter().flatten().any(|v|!v.is_finite()){return Err(invalid("nonfinite vertex"))}
        if !triangles.is_empty(){meshes.push(TriangleMesh{name,vertices,triangles,transform});}
    }
    if meshes.is_empty(){return Err(invalid("no triangle nodes"))}
    Ok(meshes)
}
