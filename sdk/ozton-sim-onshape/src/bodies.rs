use crate::{assembly::*,geometry::{TriangleMesh,Bounds},mass::Mass,math::*,traversal::{Scene,Part},vex_catalog::Component};
use ozton_sim_core::{BodySpec,ColliderShape,ColliderSpec,SimRobotSpec,FootprintSpec};
use std::collections::BTreeMap;

struct UnionFind(Vec<usize>);
impl UnionFind{
    fn find(&mut self,mut i:usize)->usize{
        while self.0[i]!=i{self.0[i]=self.0[self.0[i]];i=self.0[i];}
        i
    }
    fn union(&mut self,ids:impl IntoIterator<Item=usize>){
        let mut iter=ids.into_iter();
        if let Some(first)=iter.next(){
            let mut root=self.find(first);
            for i in iter{
                let other=self.find(i);
                self.0[root.max(other)]=root.min(other);
                root=root.min(other);
            }
        }
    }
}

fn clusters(scene:&mut Scene,masses:&[Mass])->Vec<Vec<usize>>{
    let mut sets=UnionFind((0..scene.parts.len()).collect());
    for group in &scene.rigid{sets.union(group.clone());}
    for f in &scene.features{
        if !matches!(f.kind().as_str(),"FASTENED"|"GROUP"|"MATEGROUP"|"MATE_GROUP"){continue}
        let data=&f.data.feature_data;
        let mut ids=vec![];
        for path in data.mated_entities.iter().map(|e|e.mated_occurrence.as_slice()).chain(data.mate_group_occurrences.iter().map(GroupOccurrence::path)){
            let key=[f.scope.as_slice(),path].concat();
            if let Some(range)=scene.paths.get(&key){
                if f.kind()=="FASTENED"{ids.extend(range.clone().next());}else{ids.extend(range.clone());}
            }else{scene.warnings.push(format!("{} refers to missing {}",f.id(),key.join("/")))}
        }
        sets.union(ids);
    }
    let mut groups=BTreeMap::<usize,Vec<_>>::new();
    for i in 0..scene.parts.len(){groups.entry(sets.find(i)).or_default().push(i);}
    let mut groups:Vec<_>=groups.into_values().collect();
    let score=|g:&Vec<usize>|{
        let fixed=g.iter().any(|i|scene.parts[*i].fixed);
        let mut structural=0.;
        let mut wheels=0;
        let mut total=0.;
        for &i in g{
            total+=masses[i].kg;
            match scene.parts[i].component{
                Component::Channel|Component::Unknown=>structural+=masses[i].kg,
                Component::Wheel(..)=>wheels+=1,_=>{}
            }
        }
        (fixed,structural,wheels,total)
    };
    let chassis=groups.iter().enumerate().max_by(|(_,a),(_,b)|score(a).partial_cmp(&score(b)).unwrap_or(std::cmp::Ordering::Equal)).unwrap().0;
    groups.swap(0,chassis);
    groups
}

fn bounds(parts:&[Part],meshes:&[TriangleMesh],ids:impl Iterator<Item=usize>)->Bounds{
    Bounds::from_points(ids.flat_map(|i|{
        let p=&parts[i];
        let local=p.mesh.and_then(|i|meshes[i].aabb()).unwrap_or_else(||Bounds{min:scale(p.size,-0.5),max:scale(p.size,0.5)});
        local.corners().map(move|c|point(p.pose,c))
    })).unwrap()
}

fn orient(parts:&mut [Part],meshes:&[TriangleMesh],chassis:&[usize],up:&str)->Matrix{
    let wheel_centers=|p:&Part|if let Component::Wheel(_,r)=p.component{Some((p.position(),r))}else{None};
    let wheels:Vec<_>=parts.iter().filter_map(wheel_centers).collect();
    let extent=Bounds::from_points(wheels.iter().map(|w|w.0)).map_or([0.;3],Bounds::size);
    // A horizontal wheel plane disambiguates Y-up exports when there are
    // wheels on both sides and both ends. Otherwise retain Onshape's Z-up.
    let y_up=up.eq_ignore_ascii_case("y") || (up.is_empty() && wheels.len()>=3 && extent[1]<0.01 && extent[0].min(extent[2])>0.05);
    let rotation=if y_up{frame(X,Z,scale(Y,-1.),[0.;3])}else if up.eq_ignore_ascii_case("x"){frame(Z,Y,scale(X,-1.),[0.;3])}else{ID};
    for p in &mut *parts{p.pose=mul(rotation,p.pose)}
    let b=bounds(parts,meshes,chassis.iter().copied());
    let mut origin=b.center();
    origin[2]=b.min[2];
    if let Some(w)=Bounds::from_points(parts.iter().filter_map(wheel_centers).map(|(mut c,r)|{c[2]-=r;c})){
        for (i,x) in origin[..2].iter_mut().enumerate(){if w.size()[i]>0.01{*x=w.center()[i];}}
        origin[2]=w.min[2];
    }
    let shift=translate(scale(origin,-1.));
    for p in parts{p.pose=mul(shift,p.pose);}
    mul(shift,rotation)
}

fn collider(p:&Part,local:Matrix,meshes:&[TriangleMesh])->ColliderSpec{
    let mut pose=mul(local,translate(p.center));
    let shape=match p.component{
        Component::Wheel(_,r)|Component::Intake(r)=>{
            let z=unit(p.axis);
            let x=unit(cross(if z[2].abs()<0.9{Z}else{Y},z));
            pose=mul(pose,frame(x,cross(z,x),z,[0.;3]));
            ColliderShape::Cylinder{half_height_m:p.size.into_iter().fold(f64::INFINITY,f64::min)/2.,radius_m:r}
        }
        Component::Unknown if p.mesh.is_some()=>{
            pose=local;
            meshes[p.mesh.unwrap()].convex_points()
        }
        _=>{
            let half_extents_m=if let Some((obb,size))=p.mesh.and_then(|m|meshes[m].obb()){
                pose=mul(local,obb);size.map(|v|v.max(0.00005))
            }else{scale(p.size,0.5)};
            ColliderShape::Box{half_extents_m}
        }
    };
    ColliderSpec{local_pos_m:pos(pose),local_quat_xyzw:quat(pose),shape,friction:0.35,restitution:0.12,is_sensor:false}
}

pub(crate) fn build(scene:&mut Scene,doc:&OnshapeAssembly,meshes:&[TriangleMesh],spec:&mut SimRobotSpec)->(Matrix,Vec<Matrix>){
    let mut masses:Vec<_>=scene.parts.iter().map(|p|Mass::part(p,meshes)).collect();
    let groups=clusters(scene,&masses);
    let rebase=orient(&mut scene.parts,meshes,&groups[0],&doc.up_axis);
    let b=bounds(&scene.parts,meshes,0..scene.parts.len());
    spec.footprint=FootprintSpec{left_m:(-b.min[0]).max(0.),right_m:b.max[0].max(0.),front_m:b.max[1].max(0.),rear_m:(-b.min[1]).max(0.),height_m:b.max[2].max(0.),tracking_origin_m:[0.;3]};
    let total=&doc.mass_properties.total;
    let mut sum=Mass::combine(&masses.iter().zip(&scene.parts).map(|(m,p)|m.transform(p.pose)).collect::<Vec<_>>());
    if let Some(kg)=total.mass.first().filter(|m|**m>0.){
        let factor=*kg/sum.kg;
        for m in &mut masses{m.kg*=factor;m.tensor=m.tensor.map(|x|x*factor);}
        sum.tensor=sum.tensor.map(|x|x*factor);
        sum.kg=*kg;
    }
    let supplied=Mass::read(total,sum.kg,[0.;3],b.size()).transform(rebase);
    if total.centroid.len()>=3{sum.com=supplied.com;}
    if total.inertia.len()>=3 || total.principal_inertia.len()>=3{sum.tensor=supplied.tensor;}
    spec.physics.mass_kg=sum.kg;
    spec.physics.com_offset_m=sum.com;
    spec.physics.inertia_diag_kg_m2=sum.diag();
    let mut frames=vec![];
    for (index,group) in groups.iter().enumerate(){
        let base=&scene.parts[group[0]];
        let pose=if index==0{ID}else{base.pose};
        let id=if index==0{"chassis".into()}else{format!("body_{}",base.path.join("/"))};
        let name=base.name.clone();
        frames.push(pose);
        let mut colliders=vec![];
        let mut items=vec![];
        let mut mesh_node=None;
        for &i in group{
            let p=&mut scene.parts[i];
            p.body=index;
            let local=mul(inverse(pose),p.pose);
            items.push(masses[i].transform(local));
            colliders.push(collider(p,local,meshes));
            if mesh_node.is_none(){mesh_node=p.mesh.map(|m|meshes[m].name.clone());}
        }
        let m=if groups.len()==1{sum}else{Mass::combine(&items)};
        spec.bodies.push(BodySpec{id,name,is_chassis:index==0,mass_kg:m.kg,com_local_m:m.com,inertia_diag_kg_m2:m.diag(),initial_pos_local_m:pos(pose),initial_quat_xyzw:quat(pose),colliders,mesh_node});
    }
    (rebase,frames)
}
