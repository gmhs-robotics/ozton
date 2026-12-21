//! Minimal signed, read-only Onshape client. Only immutable revisions are cached.
use std::{env,fs,path::PathBuf,time::{Duration,SystemTime, UNIX_EPOCH}};
use base64::{Engine,engine::general_purpose::STANDARD};
use hmac::{Hmac,Mac};
use sha2::{Digest,Sha256};
use crate::{ImportError,OnshapeAssembly,OnshapeMassProperties,OnshapeRef};

#[derive(Clone)]
pub struct OnshapeConfig {
    pub access_key:String,
    pub secret_key:String,
    pub base_url:String,
    pub cache_dir:Option<PathBuf>,
}

impl Default for OnshapeConfig {
    fn default() -> Self {
        Self {access_key:String::new(),secret_key:String::new(),base_url:"https://cad.onshape.com".into(),cache_dir:None}
    }
}

impl OnshapeConfig {
    pub fn from_env() -> Result<Self, ImportError> {
        let key = |name| env::var(name).ok().filter(|s| !s.is_empty()).ok_or_else(||ImportError::Api(format!("missing {name}")));
        Ok(Self { access_key:key("ONSHAPE_ACCESS_KEY")?,secret_key:key("ONSHAPE_SECRET_KEY")?,
          base_url:env::var("ONSHAPE_BASE_URL").unwrap_or_else(|_|Self::default().base_url), cache_dir:None })
    }
}

impl OnshapeRef {
    pub fn parse_url(url:&str)->Result<Self,ImportError>{
        let invalid=|| ImportError::Invalid("expected an Onshape document element URL".into());
        let uri=url.trim().split('#').next().unwrap_or_default().parse::<ureq::http::Uri>().map_err(|_|invalid())?;
        if uri.scheme_str()!=Some("https") || uri.host().is_none(){return Err(invalid())}
        let parts=uri.path().trim_matches('/').split('/').collect::<Vec<_>>();
        let ["documents",did,wvm,id,"e",eid]=parts.as_slice() else{return Err(invalid())};
        let r=Self{document_id:did.to_string(),wvm_type:wvm.to_string(),wvm_id:id.to_string(),element_id:eid.to_string()};
        r.validate()?;
        Ok(r)
    }

    pub(crate) fn pin_workspace(&self, microversion: &str) -> Result<Self, ImportError> {
        if self.wvm_type != "w" {
            return Ok(self.clone());
        }
        let pinned = Self {
            wvm_type: "m".into(),
            wvm_id: microversion.into(),
            ..self.clone()
        };
        pinned.validate().map_err(|_| {
            ImportError::Api(
                "Onshape assembly response is missing a valid document microversion".into(),
            )
        })?;
        Ok(pinned)
    }

    fn validate(&self)->Result<(),ImportError>{
        if !matches!(self.wvm_type.as_str(),"w"|"v"|"m") || [&self.document_id,&self.wvm_id,&self.element_id].iter().any(|s| s.is_empty() || !s.bytes().all(|c|c.is_ascii_alphanumeric() || matches!(c,b'-'|b'_'))){
            return Err(ImportError::Invalid("invalid document, revision, or element ID".into()))
        }
        Ok(())
    }
}

/// Value of the Authorization header. Pass the already encoded query without '?'.
pub fn sign_request(cfg:&OnshapeConfig,method:&str,nonce:&str,date:&str,content_type:&str,path:&str,query:&str)->String{
    let canonical=format!("{method}\n{nonce}\n{date}\n{content_type}\n{path}\n{query}\n").to_lowercase();
    let mut mac=Hmac::<Sha256>::new_from_slice(cfg.secret_key.as_bytes()).expect("HMAC accepts any key length");
    mac.update(canonical.as_bytes());
    format!("On {}:HmacSHA256:{}",cfg.access_key,STANDARD.encode(mac.finalize().into_bytes()))
}

// IMF-fixdate in UTC. Leap days follow the Gregorian 400-year cycle.
fn http_date(secs:u64)->String{
    let mut days=secs/86400;
    let weekday=["Thu","Fri","Sat","Sun","Mon","Tue","Wed"][(days%7) as usize];
    let mut year=1970;
    let leap=|y:u64| y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400));
    while days>=365+u64::from(leap(year)){days-=365+u64::from(leap(year));year+=1;}
    let mut month=0;
    let lengths=[31,28+u64::from(leap(year)),31,30,31,30,31,31,30,31,30,31];
    while days>=lengths[month]{days-=lengths[month];month+=1;}
    let name=["Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"][month];
    format!("{weekday}, {:02} {name} {year} {:02}:{:02}:{:02} GMT",days+1,secs/3600%24,secs/60%60,secs%60)
}

pub struct OnshapeClient {
    cfg:OnshapeConfig,
    agent:ureq::Agent,
}
impl OnshapeClient {
    pub fn new(cfg:&OnshapeConfig)->Self{
        let config=ureq::Agent::config_builder().max_redirects(0).timeout_global(Some(Duration::from_secs(90))).build();
        Self{cfg:cfg.clone(),agent:config.into()}
    }
    pub fn get_assembly(&self,r:&OnshapeRef)->Result<OnshapeAssembly,ImportError>{
        self.get(r,"","includeMateFeatures=true&includeMateConnectors=true&includeNonSolids=true",|b|Ok(serde_json::from_slice(b)?))
    }
    pub fn get_mass_properties(&self,r:&OnshapeRef)->Result<OnshapeMassProperties,ImportError>{
        self.get(r,"/massproperties","",|b|Ok(serde_json::from_slice(b)?))
    }
    pub fn export_glb(&self,r:&OnshapeRef)->Result<Vec<u8>,ImportError>{
        self.get(r,"/gltf","",|b|{
            if !b.starts_with(b"glTF") {
                return Err(ImportError::Api("Onshape GLB export returned a non-binary model".into()));
            }
            Ok(b.to_vec())
        })
    }

    fn get<T>(&self,r:&OnshapeRef,endpoint:&str,query:&str,decode:impl Fn(&[u8])->Result<T,ImportError>)->Result<T,ImportError>{
        r.validate()?;
        let base=self.cfg.base_url.trim_end_matches('/');
        let invalid=||ImportError::Api("invalid Onshape HTTPS origin".into());
        let uri=base.parse::<ureq::http::Uri>().map_err(|_|invalid())?;
        let local=matches!(uri.host(),Some("localhost"|"127.0.0.1"|"[::1]")) && uri.scheme_str()==Some("http");
        if !(local || uri.scheme_str()==Some("https")) || uri.authority().is_none_or(|a|a.as_str().contains('@')) || uri.path()!="/" || uri.query().is_some(){return Err(invalid())}
        let path=format!("/api/v10/assemblies/d/{}/{}/{}/e/{}{endpoint}",r.document_id,r.wvm_type,r.wvm_id,r.element_id);
        let url=if query.is_empty(){format!("{base}{path}")}else{format!("{base}{path}?{query}")};
        let cache = self
            .cfg
            .cache_dir
            .as_ref()
            .filter(|_| r.wvm_type != "w")
            .map(|dir| {
                let extension = if endpoint == "/gltf" { "glb" } else { "json" };
                dir.join(format!("{:x}.{extension}", Sha256::digest(&url)))
            });
        if let Some(file)=&cache && let Ok(bytes)=fs::read(file) {return decode(&bytes)}
        let now=SystemTime::now().duration_since(UNIX_EPOCH).map_err(|_|ImportError::Api("invalid system clock".into()))?;
        let date=http_date(now.as_secs());
        // Bind a unique timestamp/counter to the client secret to generate the nonce.
        use std::sync::atomic::{AtomicU64,Ordering};
        static SERIAL:AtomicU64=AtomicU64::new(0);
        let mut mac=Hmac::<Sha256>::new_from_slice(self.cfg.secret_key.as_bytes()).expect("HMAC accepts any key length");
        mac.update(&now.as_nanos().to_be_bytes());
        mac.update(&SERIAL.fetch_add(1,Ordering::Relaxed).to_be_bytes());
        mac.update(&std::process::id().to_be_bytes());
        let nonce=format!("{:x}",mac.finalize().into_bytes())[..32].to_owned();
        let json="application/json";
        let auth=sign_request(&self.cfg,"GET",&nonce,&date,json,&path,query);
        let mut response=self.agent.get(url).header("On-Nonce",&nonce).header("Date",&date).header("Authorization",auth)
         .header("Content-Type",json).header("Accept",if endpoint=="/gltf"{"model/gltf-binary"}else{json})
         .call().map_err(|e|ImportError::Api(match e{ureq::Error::StatusCode(code)=>format!("HTTP {code}"),_=>"request failed".into()}))?;
        if !response.status().is_success(){return Err(ImportError::Api(format!("HTTP {}",response.status().as_u16())))}
        let bytes=response.body_mut().with_config().limit(512*1024*1024).read_to_vec().map_err(|_|ImportError::Api("failed to read response".into()))?;
        let result=decode(&bytes)?;
        if let Some(file)=cache{
            if let Some(parent)=file.parent(){fs::create_dir_all(parent)?;}
            let tmp=file.with_extension(nonce);
            fs::write(&tmp,bytes)?;
            fs::rename(tmp,file)?;
        }
        Ok(result)
    }
}

#[test]
fn utc_dates(){
    assert_eq!(http_date(0),"Thu, 01 Jan 1970 00:00:00 GMT");
    assert_eq!(http_date(951827696),"Tue, 29 Feb 2000 12:34:56 GMT");
}
