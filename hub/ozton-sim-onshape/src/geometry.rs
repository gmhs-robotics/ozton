//! Triangle meshes in metres. STL has no unit metadata, so the caller supplies scale.
use std::{fs,path::Path};
use ozton_sim_core::ColliderShape;
use crate::{ImportError,math::*};

mod gltf;

pub(crate) use gltf::decode_gltf;
pub use gltf::{load_gltf, onshape_occurrence};

#[derive(Debug,Clone)]
pub struct TriangleMesh{
    pub name:String,
    pub occurrence: Vec<String>,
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
    Ok(TriangleMesh{name:String::new(),occurrence: Vec::new(),vertices,triangles,transform:ID})
}
