use std::collections::HashMap;
use crate::{assembly::*,geometry::TriangleMesh,math::*,vex_catalog::{Component,recognize},ImportError};

pub(crate) struct Part{
    pub path:Vec<String>,pub name:String,pub fixed:bool,
    pub pose:Matrix,pub component:Component,pub size:V,pub center:V,pub axis:V,
    pub material:String,pub mass:MassPropertiesBody,pub mesh:Option<usize>,pub body:usize,
}
impl Part{
    pub fn position(&self)->V{point(self.pose,self.center)}
    pub fn direction(&self)->V{unit(rot(self.pose,self.axis))}
}
pub(crate) struct Feature<'a>{
    pub scope:Vec<String>,pub data:&'a AssemblyFeature,
}
impl Feature<'_>{
    pub fn kind(&self)->String{
        let f=self.data;
        let d=&f.feature_data;
        [&d.relation.relation_type,&d.mate_type,&f.feature_type].into_iter().find(|s|!s.is_empty()).map(|s|s.to_ascii_uppercase().replace([' ','-'],"_")).unwrap_or_default()
    }
    pub fn id(&self)->String{
        let mut path=self.scope.clone();
        path.push(self.data.id.clone());
        path.join("/")
    }
}

pub(crate) struct Scene<'a>{
    pub parts:Vec<Part>,pub features:Vec<Feature<'a>>,pub warnings:Vec<String>,
    pub paths:HashMap<Vec<String>,std::ops::Range<usize>>,
    pub rigid:Vec<std::ops::Range<usize>>,
}
struct Walker<'a>{
    doc:&'a OnshapeAssembly,meshes:&'a [TriangleMesh],
    scene:Scene<'a>,occurrences:HashMap<&'a [String],&'a Occurrence>,
}

fn compatible(a:&str,b:&str)->bool{a.is_empty()||b.is_empty()||a==b}
fn matches_definition(i:&AssemblyInstance,doc:&str,element:&str,config:&str)->bool{
    i.element_id==element && compatible(&i.document_id,doc) && compatible(&i.configuration,config)
}
impl<'a> Walker<'a>{
    fn walk(&mut self,assembly:&'a RootAssembly,prefix:&[String],parent:Matrix,fixed:bool)->Result<bool,ImportError>{
        if prefix.len()>self.doc.sub_assemblies.len().min(128){return Err(ImportError::Invalid("recursive or excessively nested assembly".into()))}
        let start=self.scene.parts.len();
        let mut moving=false;
        for data in assembly.features.iter().filter(|f|!f.suppressed){
            let feature=Feature{scope:prefix.to_vec(),data};
            moving|=matches!(feature.kind().as_str(),"REVOLUTE"|"SLIDER"|"CYLINDRICAL"|"BALL"|"PIN_SLOT"|"PINSLOT"|"PLANAR"|"PARALLEL");
            self.scene.features.push(feature);
        }
        for i in assembly.instances.iter().filter(|i|!i.suppressed){
            if i.id.is_empty(){return Err(ImportError::Invalid("instance is missing id".into()))}
            let mut path=prefix.to_vec();
            path.push(i.id.clone());
            // Full root paths are already in assembly space. Local snapshots
            // instead store a transform per level, relative to its parent.
            let absolute=self.occurrences.get(path.as_slice()).copied();
            let local=absolute.or_else(||assembly.occurrences.iter().find(|o|o.path.as_slice()==std::slice::from_ref(&i.id)));
            if local.is_some_and(|o|o.suppressed){continue}
            let pose=absolute.map_or_else(||mul(parent,local.map(|o|o.transform).or(i.transform).unwrap_or(ID)),|o|o.transform);
            let grounded=fixed||i.fixed||local.is_some_and(|o|o.fixed);
            let first=self.scene.parts.len();
            if i.instance_type.eq_ignore_ascii_case("assembly") || (i.part_id.is_empty() && !i.element_id.is_empty() && i.instance_type.is_empty() && self.doc.sub_assemblies.iter().any(|s|s.element_id==i.element_id)){
                let Some(sub)=self.doc.sub_assemblies.iter().find(|s|matches_definition(i,&s.document_id,&s.element_id,&s.configuration))else{
                    self.scene.warnings.push(format!("Missing subassembly {}",path.join("/")));continue
                };
                moving|=self.walk(sub,&path,pose,grounded)?;
            }else{
                self.leaf(i,path.clone(),pose,grounded);
            }
            if self.scene.paths.insert(path,first..self.scene.parts.len()).is_some(){return Err(ImportError::Invalid("duplicate instance path".into()))}
        }
        if (assembly.is_rigid || (!prefix.is_empty() && !moving)) && start<self.scene.parts.len(){self.scene.rigid.push(start..self.scene.parts.len());}
        Ok(moving && !assembly.is_rigid)
    }

    fn leaf(&mut self,i:&AssemblyInstance,path:Vec<String>,pose:Matrix,fixed:bool){
        let info=self.doc.parts.iter().find(|p|!i.part_id.is_empty() && p.part_id==i.part_id && matches_definition(i,&p.document_id,&p.element_id,&p.configuration)).unwrap_or(i);
        let name=[&i.name,&info.name,&i.id].into_iter().find(|n|!n.is_empty()).unwrap().clone();
        let key=path.join("/");
        let names=[&key,&i.id,&name,&i.part_id];
        let mesh=names.iter().filter(|s|!s.is_empty()).find_map(|s|self.meshes.iter().position(|m|m.name==s.as_str()))
          .or_else(||self.meshes.iter().position(|m|m.name.eq_ignore_ascii_case(name.split(" <").next().unwrap_or(&name))));
        let bounds=mesh.and_then(|index|self.meshes[index].aabb());
        let dimensions=i.dimensions.or(info.dimensions).or(bounds.map(|b|b.size()));
        let sku=i.part_number.as_ref().or(info.part_number.as_ref()).map_or("",String::as_str);
        let component=recognize(&name,sku,dimensions);
        let size=dimensions.unwrap_or_else(||component.defaults().0).map(|x|x.abs().max(0.0001));
        let center=bounds.map_or([0.;3],|b|b.center());
        let mass=[&key,&i.id,&i.part_id].iter().filter(|s|!s.is_empty()).find_map(|s|self.doc.mass_properties.bodies.get(*s)).or(i.mass_properties.as_ref()).or(info.mass_properties.as_ref()).cloned().unwrap_or_default();
        let material=i.material.as_ref().or(info.material.as_ref()).unwrap_or(&name).to_lowercase();
        let axis=i.axis.or(info.axis).unwrap_or_else(||component.axis(size));
        self.scene.parts.push(Part{path,name,fixed,pose,component,size,center,axis,material,mass,mesh,body:0});
    }
}
pub(crate) fn traverse<'a>(doc:&'a OnshapeAssembly,meshes:&'a [TriangleMesh])->Result<Scene<'a>,ImportError>{
    let mut walker=Walker{doc,meshes,occurrences:doc.root_assembly.occurrences.iter().map(|o|(o.path.as_slice(),o)).collect(),
        scene:Scene{parts:vec![],features:vec![],warnings:vec![],paths:HashMap::new(),rigid:vec![]}};
    walker.walk(&doc.root_assembly,&[],ID,false)?;
    if walker.scene.parts.is_empty(){return Err(ImportError::Invalid("no active leaf parts in assembly".into()))}
    Ok(walker.scene)
}
