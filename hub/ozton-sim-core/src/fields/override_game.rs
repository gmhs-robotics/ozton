//! 2026-2027 VEX V5 Override competition field geometry, piece placement, and SC1-SC8 / RSC3 scoring.
//!
//! Full Appendix A layout and deterministic scoring pipeline live here.

#[path = "override_layout.rs"]
mod layout;

use rapier3d_f64::{math::{Pose, Rotation, Vector},parry::{query::intersection_test,shape::Cylinder}};
use crate::field::{Alliance, GamePieceKind, PinHalfColor, ToggleState,
    CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec, MatchMode, RobotScorePose,
    ScoreBreakdown,
};

pub struct OverrideCompetitionField;

impl CompetitionField for OverrideCompetitionField {
    fn id(&self) -> &str {
        "override"
    }

    fn name(&self) -> &str {
        "VEX V5 Override (2026-2027)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        let mut field=FieldSpec {
            id: match mode {
                MatchMode::CodingSkills | MatchMode::DriverSkills => "override_skills".into(),
                _ => "override_match".into(),
            },
            name: self.name().into(),
            mode,
            half_extents_m: [1.7832, 1.7832],
            wall_height_m: 11.54 * 0.0254,
            wall_thickness_m: 0.04,
            floor_material: crate::ContactMaterial::EvaFoam,
            wall_material: crate::ContactMaterial::FieldPlastic,
            floor_restitution: 0.18,
            static_obstacles: Vec::new(),
            goals: Vec::new(),
            toggles: Vec::new(),
            zones: Vec::new(),
            pieces: Vec::new(),
        };
        layout::populate(&mut field, is_skills(mode));
        field
    }

    fn evaluate_score(&self,spec:&FieldSpec,pieces:&[DynamicPieceState],toggles:&[DynamicToggleState],robots:&[RobotScorePose],auton_phase:bool)->ScoreBreakdown{
        let mut score=ScoreBreakdown{field_id:spec.id.clone(),mode:spec.mode,..Default::default()};
        let skills=is_skills(spec.mode);
        let auton=auton_phase && !skills;
        for toggle in toggles {
            let angle=match toggle.state {ToggleState::Red=>-25.,ToggleState::Blue=>25.,ToggleState::Neutral=>0.};
            let seated=!toggle.touched_by_robot && (toggle.angle_rad.to_degrees()-angle).abs()<=1.;
            score.toggle_states.insert(toggle.quadrant.clone(),if seated {toggle.state} else {ToggleState::Neutral});
        }
        if !auton && let Some(zone)=spec.zones.iter().find(|z| z.id=="midfield"){
            for r in robots.iter().filter(|r| intersects(r,&zone.polygon_xy_m)){
                match r.alliance{
                    Alliance::Red=>score.red_midfield_robots+=1,
                    Alliance::Blue=>score.blue_midfield_robots+=1,
                }
            }
        }
        let midfield=match score.red_midfield_robots.cmp(&score.blue_midfield_robots){
            std::cmp::Ordering::Greater=>ToggleState::Red,
            std::cmp::Ordering::Less=>ToggleState::Blue,
            _=>ToggleState::Neutral,
        };
        let stacks=Stacks::build(spec,pieces);
        let mut eligible=[[0u32;2];2];
        for (goal_idx,goal) in spec.goals.iter().enumerate(){
            let side=goal.quadrant.as_ref().map(|q|if q.starts_with("red"){ToggleState::Red}else{ToggleState::Blue});
            let owner=goal.quadrant.as_ref().map_or(midfield,|q|score.toggle_states.get(q).copied().unwrap_or_default());
            let mut counts=[0u32;2];
            for (i,p) in pieces.iter().enumerate().filter(|(i,_)| stacks.goal[*i]==Some(goal_idx)){
                if p.kind==GamePieceKind::Cup {score.placed_cups+=1;continue;}
                score.placed_pins+=1;
                let Some(colors)=p.pin_halves else {continue};
                for (half,color) in colors.into_iter().enumerate(){
                    if stacks.hidden[i][half]{continue;}
                    let beneficiary=match color{
                        PinHalfColor::Red=>ToggleState::Red,
                        PinHalfColor::Blue=>ToggleState::Blue,
                        PinHalfColor::Yellow=>owner,
                    };
                    let yellow=color==PinHalfColor::Yellow;
                    if skills{
                        let valid=match side{
                            Some(s)=>beneficiary==s,
                            None=>!yellow || score.red_midfield_robots+score.blue_midfield_robots>0,
                        };
                        if valid {score.skills_score+=if yellow{10}else{5};}
                        continue;
                    }
                    match beneficiary{
                        ToggleState::Red=>{counts[0]+=1;score.red_yellow_halves+=u32::from(yellow);}
                        ToggleState::Blue=>{counts[1]+=1;score.blue_yellow_halves+=u32::from(yellow);}
                        ToggleState::Neutral=>{}
                    }
                }
            }
            score.red_scored_halves+=counts[0];
            score.blue_scored_halves+=counts[1];
            // SC8 excludes goals across the autonomous line, even for owned yellow.
            for (i,team) in [ToggleState::Red,ToggleState::Blue].into_iter().enumerate(){
                if side.is_none_or(|s|s==team){
                    eligible[i][0]+=counts[i];
                    eligible[i][1]+=u32::from(counts[i]>=2);
                }
            }
        }
        if skills {
            if score.red_midfield_robots+score.blue_midfield_robots>0 {score.skills_score+=8;}
            return score;
        }
        // Yellow is included in the scored-half count, with five additional points.
        score.red_score=(5*(score.red_scored_halves+score.red_yellow_halves)+8*score.red_midfield_robots) as i32;
        score.blue_score=(5*(score.blue_scored_halves+score.blue_yellow_halves)+8*score.blue_midfield_robots) as i32;
        if auton {
            (score.red_auton_bonus,score.blue_auton_bonus)=match score.red_score.cmp(&score.blue_score){
                std::cmp::Ordering::Greater=>(12,0),
                std::cmp::Ordering::Less=>(0,12),
                _=>(6,6),
            };
            let awp=|i:usize,team|eligible[i][0]>=6 && eligible[i][1]>=2 && !robots.iter().any(|r|r.alliance==team && r.touching_perimeter);
            score.red_awp=awp(0,Alliance::Red);
            score.blue_awp=awp(1,Alliance::Blue);
        }
        score
    }
}
fn is_skills(mode:MatchMode)->bool{matches!(mode,MatchMode::CodingSkills|MatchMode::DriverSkills)}

// Separating axis test also handles crossing edges and a zone wholly inside a robot.
fn intersects(robot:&RobotScorePose,polygon:&[[f64;2]])->bool{
    if polygon.len()<3{return false;}
    let (s,c)=robot.heading_rad.sin_cos();
    let [w,h]=robot.footprint_half_extents_m;
    let edges=polygon.iter().zip(polygon.iter().cycle().skip(1)).map(|(a,b)|[a[1]-b[1],b[0]-a[0]]);
    [[c,s],[-s,c]].into_iter().chain(edges).all(|[u,v]|{
        let radius=w*(u*c+v*s).abs()+h*(v*c-u*s).abs();
        let mut low=f64::INFINITY;
        let mut high=f64::NEG_INFINITY;
        for [x,y] in polygon{
            let d=(x-robot.x_m)*u+(y-robot.y_m)*v;
            low=low.min(d);high=high.max(d);
        }
        low<=radius && high>=-radius
    })
}

struct Stacks{
    goal:Vec<Option<usize>>,
    hidden:Vec<[bool;2]>,
}

// A cavity or pin half is a finite cylinder, including when inverted or leaning.
struct Volume {pose:Pose, shape:Cylinder}
impl Volume{
    fn new(center:Vector,orientation:Rotation,half:f64,radius:f64)->Self{
        Self{pose:Pose::from_parts(center,orientation*Rotation::from_rotation_x(core::f64::consts::FRAC_PI_2)),
            shape:Cylinder::new(half,radius)}
    }
    fn overlaps(&self,other:&Self)->bool{
        let reach=self.shape.half_height.hypot(self.shape.radius)+other.shape.half_height.hypot(other.shape.radius);
        self.pose.translation.distance_squared(other.pose.translation)<reach*reach &&
        intersection_test(&self.pose,&self.shape,&other.pose,&other.shape).is_ok_and(|r| r == true.into())
    }
}

impl Stacks{
    fn build(spec:&FieldSpec,pieces:&[DynamicPieceState])->Self{
        let mut stacks=Self{goal:vec![None;pieces.len()],hidden:vec![[false;2];pieces.len()]};
        let mut halves=Vec::new();
        let mut cavities=Vec::new();
        for (i,p) in pieces.iter().enumerate().filter(|(_,p)|p.active){
            let q=Rotation::from_array(p.quat_xyzw).normalize();
            let h=p.half_len_m*0.5;
            for half in 0..2{
                let center=Vector::from(p.pos_m)+q*Vector::Z*if half==0{-h}else{h};
                match p.kind{
                    // Ignore contact at the dividing plane and sub-mm solver slop.
                    GamePieceKind::Pin=>halves.push((i,half,Volume::new(center,q,(h-0.0005).max(0.),p.radius_m))),
                    GamePieceKind::Cup=>cavities.push((i,p.cup_top_opaque==(half==1),Volume::new(center,q,h,p.radius_m*0.8))),
                    _=>{}
                }
            }
        }
        let mut edges=vec![Vec::new();pieces.len()];
        let mut queue=std::collections::VecDeque::new();
        // Only a unique occupant can extend the placement graph. Occlusion
        // still applies to any half inside an overcrowded opaque cavity.
        let mut occupant=|volume:&Volume,opaque:bool|{
            let mut hits=halves.iter().filter(|(_,_,v)|volume.overlaps(v)).map(|(i,half,_)|{
                stacks.hidden[*i][*half]|=opaque;
                *i
            });
            let first=hits.next();
            if hits.count()==0 {first} else {None}
        };
        for (g,goal) in spec.goals.iter().enumerate(){
            let [x,y]=goal.center_m;
            let h=(goal.top_m-goal.riser_m)*0.5;
            let vol=Volume::new(Vector::new(x,y,goal.top_m-h),Rotation::IDENTITY,h,goal.opening_radius_m);
            if let Some(pin)=occupant(&vol,true){queue.push_back((pin,g));}
        }
        for (cup,opaque,vol) in cavities{
            if let Some(pin)=occupant(&vol,opaque){
                edges[pin].push(cup);
                edges[cup].push(pin);
            }
        }
        while let Some((i,g))=queue.pop_front(){
            if stacks.goal[i].is_some(){continue}
            stacks.goal[i]=Some(g);
            queue.extend(edges[i].iter().map(|&other|(other,g)));
        }
        stacks
    }
}
