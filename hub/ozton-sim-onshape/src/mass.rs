//! Transform each centroidal inertia tensor into the cluster frame before
//! applying the parallel-axis theorem. The simulator stores its diagonal.
use crate::{MassPropertiesBody,geometry::TriangleMesh,math::*,traversal::Part,vex_catalog::Component};
#[derive(Clone,Copy,Debug)]
pub(crate) struct Mass{
    pub kg:f64,pub com:V,pub tensor:[f64;9],
}
fn diagonal(v:V)->[f64;9]{[v[0],0.,0.,0.,v[1],0.,0.,0.,v[2]]}
impl Mass{
    pub fn part(p:&Part,meshes:&[TriangleMesh])->Self{
        let density=if p.material.contains("steel") || p.component==Component::Shaft{7850.}
            else if p.material.contains("alum") || p.component==Component::Channel{2700.}else{1200.};
        let volume=p.mass.volume.first().copied().filter(|v|*v>0.).or_else(||p.mesh.map(|i|meshes[i].volume()).filter(|v|*v>0.));
        let fallback=if let Some(v)=volume{v*density}else if p.component==Component::Unknown{p.size.iter().product::<f64>()*density}else{p.component.defaults().1};
        Self::read(&p.mass,fallback,p.center,p.size)
    }
    pub fn read(m:&MassPropertiesBody,fallback:f64,center:V,size:V)->Self{
        let kg=m.mass.first().copied().filter(|x|*x>0.).unwrap_or(fallback);
        let com=m.centroid.get(..3).map_or(center,|s|s.try_into().unwrap());
        let tensor=if let Some(s)=m.inertia.get(..9){s.try_into().unwrap()}
        else if let Some(s)=m.inertia.get(..3).or_else(||m.principal_inertia.get(..3)){diagonal(s.try_into().unwrap())}
        else{diagonal(std::array::from_fn(|i|kg*(dot(size,size)-size[i]*size[i])/12.))};
        Self{kg,com,tensor}
    }
    pub fn transform(self,t:Matrix)->Self{
        let tensor=std::array::from_fn(|n|{
            let (i,j)=(n/3,n%3);
            (0..9).map(|k|t[4*i+k/3]*self.tensor[k]*t[4*j+k%3]).sum()
        });
        Self{com:point(t,self.com),tensor,..self}
    }
    pub fn diag(self)->V{std::array::from_fn(|i|self.tensor[4*i].max(1e-12))}
    pub fn combine(items:&[Self])->Self{
        let kg=items.iter().map(|p|p.kg).sum::<f64>();
        let com=items.iter().fold([0.;3],|s,p|add(s,scale(p.com,p.kg/kg)));
        let mut tensor=[0.;9];
        for p in items{
            let d=sub(p.com,com);
            for (k,v) in tensor.iter_mut().enumerate(){
                let r2=if k%4==0{dot(d,d)}else{0.};
                *v+=p.tensor[k]+p.kg*(r2-d[k/3]*d[k%3]);
            }
        }
        Self{kg,com,tensor}
    }
}
