import * as T from 'three';
import {Vec3} from '../../physics/src/math-utils.js';
import {Layers} from '../../physics/src/collision-system.js';
const bound=(v,a,b)=>Math.max(a,Math.min(b,v));
const dist=(a,b)=>Math.hypot(a.x-b.x,a.z-b.z);
export function blocked(collision,x,y,z,r=.32,height=1.72){
  const center=new Vec3(x,y+height/2,z);
  for(const col of collision.queryPoint(center,Layers.STATIC,Math.max(height/2,r)+.1)){
    if(col.type!=='box')continue;
    const p=col.quat.rotateInv(new Vec3(x-col.center.x,y+height/2-col.center.y,z-col.center.z));
    if(Math.abs(p.y)<col.half.y+height/2-.035&&Math.abs(p.x)<col.half.x+r&&Math.abs(p.z)<col.half.z+r)return true;
  }
  return false;
}
export function walkStep(collision,p,dx,dz,car=null){
  let x=p.x+dx,z=p.z+dz;
  if(Math.abs(x)>474||Math.abs(z)>474)return false;
  const ground=collision.groundBelow(x,p.y+.5,z,.95);
  if(!ground||Math.abs(ground.point.y-p.y)>.46||ground.normal.y<.6)return false;
  const y=ground.point.y;
  if(blocked(collision,x,y,z))return false;
  if(car&&Math.abs(car.position.y-y)<2){
    const c=car.quat.rotateInv(new Vec3(x-car.position.x,0,z-car.position.z));
    if(Math.abs(c.x)<1.25&&Math.abs(c.z)<2.57)return false;
  }
  p.set(x,y,z);return true;
}
export function exitSpot(collision,car){
  const a=car.quat.yaw();
  for(const [u,v] of [[-1.6,0],[1.6,0],[-2.2,-.4],[2.2,-.4],[0,-3],[0,3]]){
    const x=car.position.x+Math.cos(a)*u+Math.sin(a)*v,z=car.position.z-Math.sin(a)*u+Math.cos(a)*v;
    const ground=collision.groundBelow(x,car.position.y+.45,z,2.1);
    if(ground&&Math.abs(x)<474&&Math.abs(z)<474&&!blocked(collision,x,ground.point.y,z))return new T.Vector3(x,ground.point.y,z);
  }
  return null;
}
const common={skin:new T.MeshStandardMaterial({color:0xc38d63,roughness:.88}),hair:new T.MeshStandardMaterial({color:0x282421,roughness:.94}),pants:new T.MeshStandardMaterial({color:0x313d4b,roughness:.9}),shoe:new T.MeshStandardMaterial({color:0x272b2c,roughness:.91}),white:new T.MeshStandardMaterial({color:0xd9d8cb,roughness:.9})};
const shapes={box:new T.BoxGeometry(1,1,1),sphere:new T.SphereGeometry(1,12,8),cyl:new T.CylinderGeometry(1,1,1,10)};
function part(parent,shape,mat,x,y,z,sx,sy,sz){const m=new T.Mesh(shapes[shape],mat);m.position.set(x,y,z);m.scale.set(sx,sy,sz);parent.add(m);return m}
function joint(root,x,y,z){const g=new T.Group();g.position.set(x,y,z);root.add(g);return g}
export function person(color=0x456b7d){
  const root=new T.Group(),body=joint(root,0,.92,0);
  const shirt=new T.MeshStandardMaterial({color,roughness:.9});
  part(body,'sphere',shirt,0,.25,0,.225,.33,.13);
  part(body,'cyl',common.pants,0,.02,0,.17,.18,.11);
  part(body,'cyl',common.skin,0,.59,0,.061,.14,.062);
  part(body,'sphere',common.skin,0,.73,.01,.111,.145,.105);
  part(body,'sphere',common.hair,0,.818,-.014,.116,.085,.109);
  part(body,'sphere',common.skin,0,.72,.106,.022,.03,.021);
  for(const x of [-.105,.105])part(body,'sphere',common.skin,x,.72,0,.02,.034,.02);
  for(const x of [-.042,.042])part(body,'sphere',common.hair,x,.755,.102,.008,.006,.003);
  const arms=[],legs=[];
  for(const side of [-1,1]){
    let arm=joint(body,side*.216,.46,0),elbow=joint(arm,0,-.23,0);
    part(arm,'sphere',shirt,0,-.09,0,.085,.177,.09);
    part(elbow,'cyl',common.skin,0,-.10,0,.047,.21,.046);
    part(elbow,'sphere',common.skin,0,-.223,.012,.05,.077,.045);
    elbow.rotation.x=-.1;arm.rotation.z=side*.09;arms.push(arm);
    const leg=joint(root,side*.093,.93,0),knee=joint(leg,0,-.405,0);
    part(leg,'cyl',common.pants,0,-.2,0,.085,.41,.09);
    part(knee,'cyl',common.pants,0,-.185,0,.069,.37,.075);
    part(knee,'box',common.shoe,0,-.41,.054,.14,.105,.27);
    part(knee,'box',common.white,0,-.458,.054,.142,.025,.27);
    legs.push({leg,knee});
  }
  root.userData.animate=(phase,motion)=>{
    body.rotation.x=0;
    body.position.y=.92+Math.abs(Math.sin(phase))*.03*motion;
    for(let i=0;i<2;i++){
      const s=Math.sin(phase+i*Math.PI)*motion;
      legs[i].leg.rotation.x=s*.47;legs[i].knee.rotation.x=Math.max(0,-s)*.58;
      arms[i].rotation.x=-s*.48;
    }
  };
  let helmet;
  root.userData.ridePose=()=>{
    if(!helmet){
      helmet=joint(body,0,.74,.018);helmet.rotation.x=-.59;
      const shell=new T.MeshStandardMaterial({color:0x252b32,roughness:.31,metalness:.28});
      const visor=new T.MeshStandardMaterial({color:0x345464,roughness:.14,metalness:.62});
      const stripe=new T.MeshStandardMaterial({color:0x91c739,roughness:.49});
      part(helmet,'sphere',shell,0,0,0,.151,.181,.174);
      part(helmet,'sphere',visor,0,.012,.092,.149,.082,.111);
      part(helmet,'sphere',shell,0,-.082,.104,.132,.067,.11);
      for(const side of [-1,1]){
        part(helmet,'sphere',stripe,side*.057,.052,-.026,.017,.129,.157);
        part(helmet,'sphere',shell,side*.147,.005,.041,.014,.031,.031);
        part(body,'sphere',stripe,side*.195,.45,0,.061,.032,.105);
      }
      root.traverse(m=>{if(m.isMesh)m.castShadow=true});
    }
    body.position.y=.92; body.rotation.x=.80;
    for(let i=0;i<2;i++){
      const side=i===0?-1:1;
      legs[i].leg.position.x=side*.148;legs[i].leg.rotation.set(-1.22,0,side*.38);
      legs[i].knee.rotation.x=1.95;
      arms[i].rotation.set(-1.74,0,side*.16);
      arms[i].children[0].rotation.x=-.55;
    }
  };
  root.userData.divePose=(t,landing)=>{
    const k=landing?Math.sin(Math.PI*t):Math.sin(Math.PI*Math.min(1,t*.85));
    body.rotation.x=landing?1.1*(1-t):1.15*k;
    body.position.y=.92-(landing?.53*(1-t):.19*k);
    for(let i=0;i<2;i++){arms[i].rotation.x=landing?-1.4*(1-t):-2.5*k;legs[i].leg.rotation.x=landing?-.9*(1-t):.55*k;legs[i].knee.rotation.x=.8*k;}
  };
  return root;
}

export class BasicWalk {
 constructor({scene,renderer,camera,collision,car,vehicle,keys,ready,resetCar}){
 Object.assign(this,{scene,renderer,camera,collision,car,vehicle,keys,ready,resetCar});
 this.cooldown=0;this.walking=false;this.first=false;this.pos=new T.Vector3();this.yaw=0;this.pitch=0;this.phase=0;this.joy={x:0,y:0};this.run=false;
 this.player=person();this.player.visible=false;scene.add(this.player);
 const style=document.createElement('style');style.textContent=`#walk-action{position:fixed;right:12px;top:50%;z-index:20;min-width:76px;min-height:44px;background:#205e50;color:white;border:1px solid #fff6;border-radius:10px}#walk-note{position:fixed;top:52px;left:8px;z-index:20;color:white;background:#18232ddd;padding:6px;border-radius:6px;pointer-events:none}#walk-joy{position:fixed;bottom:20px;left:22px;width:112px;height:112px;border-radius:50%;background:#22334499;border:1px solid #fff8;touch-action:none;z-index:20}#walk-knob{position:absolute;left:34px;top:34px;width:44px;height:44px;border-radius:50%;background:#fff9;pointer-events:none}#walk-run{position:fixed;right:20px;bottom:22px;width:64px;height:64px;border-radius:50%;z-index:20;touch-action:none}`;document.head.append(style);
 const mk=(tag,id,parent=document.body)=>{const e=document.createElement(tag);e.id=id;parent.append(e);return e};
 this.action=mk('button','walk-action');this.action.onclick=()=>this.interact();this.noteEl=mk('div','walk-note');this.joyEl=mk('div','walk-joy');this.knob=mk('div','walk-knob',this.joyEl);this.runButton=mk('button','walk-run');this.runButton.textContent='跑';
 this.diveButton=mk('button','walk-dive');this.diveButton.textContent='飞扑';this.diveButton.style.cssText='position:fixed;right:94px;bottom:25px;width:64px;height:64px;border-radius:50%;z-index:20;touch-action:none';this.diveButton.onclick=()=>this.startDive();this.dive=null;this.cooldown=0;
 addEventListener('keydown',e=>{if(e.code==='Space'&&this.walking){e.preventDefault();if(!e.repeat)this.startDive()}});
 let touch=null;const move=e=>{const r=this.joyEl.getBoundingClientRect(),x=e.clientX-r.left-r.width/2,y=e.clientY-r.top-r.height/2,k=Math.max(40,Math.hypot(x,y));this.joy.x=x/k;this.joy.y=-y/k;this.knob.style.transform=`translate(${40*x/k}px,${40*y/k}px)`};
 this.joyEl.onpointerdown=e=>{if(touch!==null)return;touch=e.pointerId;this.joyEl.setPointerCapture(touch);move(e)};this.joyEl.onpointermove=e=>{if(e.pointerId===touch)move(e)};this.joyEl.onpointerup=this.joyEl.onpointercancel=this.joyEl.onlostpointercapture=e=>{if(e.pointerId===touch){touch=null;this.clear()}};
 this.runButton.onpointerdown=e=>{this.runButton.setPointerCapture(e.pointerId);this.run=true};this.runButton.onpointerup=this.runButton.onpointercancel=this.runButton.onlostpointercapture=()=>this.run=false;
 const canvas=renderer.domElement;let look=null,lx=0,ly=0;canvas.addEventListener('pointerdown',e=>{if(!this.walking||look!==null)return;look=e.pointerId;lx=e.clientX;ly=e.clientY;canvas.setPointerCapture(look)});canvas.addEventListener('pointermove',e=>{if(!this.walking||e.pointerId!==look)return;this.yaw-=(e.clientX-lx)*.005;this.pitch=bound(this.pitch-(e.clientY-ly)*.003,-.65,.65);lx=e.clientX;ly=e.clientY});for(const ev of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(ev,e=>{if(e.pointerId===look)look=null});
 addEventListener('blur',()=>this.clear());document.addEventListener('visibilitychange',()=>this.clear());addEventListener('keydown',e=>{if(!e.repeat&&e.key.toLowerCase()==='e')this.interact()});this.setMode(false);
 }
 clear(){this.keys.clear();this.joy.x=this.joy.y=0;this.run=false;this.knob.style.transform='none'}
 note(s){this.noteEl.textContent=s;this.until=performance.now()+3000}
 setMode(w){this.walking=w;this.dive=null;this.diveButton.style.display=w?'block':'none';this.clear();this.player.visible=w&&!this.first;this.action.textContent=w?'上车':'下车';this.joyEl.style.display=this.runButton.style.display=w?'block':'none';document.getElementById('drive').style.display=w?'none':'flex';this.noteEl.style.display=w?'block':'none'}
 interact(){if(this.dive)return;if(!this.ready())return;this.noteEl.style.display='block';if(!this.walking){if(Math.abs(this.car.speedKmh)>2){this.note('先停车');return}const p=exitSpot(this.collision,this.car);if(!p){this.note('请换个停车位置');return}this.pos.copy(p);this.yaw=this.car.quat.yaw();this.pitch=0;this.first=false;this.setMode(true);this.note('摇杆移动 · 拖动视角')}else if(dist(this.pos,this.car.position)<3.7&&Math.abs(this.pos.y-this.car.position.y)<2){this.setMode(false)}else this.note('靠近摩托车再上车')}
 toggleView(){if(!this.walking)return false;this.first=!this.first;this.player.visible=!this.first;return true}
 reset(){this.setMode(false);this.resetCar()}
 startDive(){if(!this.walking||this.dive||this.cooldown>0)return;
 let u=this.joy.x+(this.keys.has('right')?1:0)-(this.keys.has('left')?1:0),v=this.joy.y+(this.keys.has('gas')?1:0)-(this.keys.has('brake')?1:0);if(Math.hypot(u,v)<.1){u=0;v=1}const a=Math.atan2(Math.sin(this.yaw)*v-Math.cos(this.yaw)*u,Math.cos(this.yaw)*v+Math.sin(this.yaw)*u);this.dive={a,t:0,land:false,speed:this.run?6.8:4.8};this.cooldown=1.5;}
 diveStep(dt){const d=this.dive;d.t+=dt;if(!d.land){const n=Math.max(1,Math.ceil(d.speed*dt/.08));for(let i=0;i<n;i++){if(!walkStep(this.collision,this.pos,Math.sin(d.a)*d.speed*dt/n,Math.cos(d.a)*d.speed*dt/n,this.car)){d.land=true;d.t=0;break}}if(d.t>=.55){d.land=true;d.t=0}}const t=Math.min(1,d.t/(d.land?.48:.55));this.player.position.copy(this.pos);this.player.position.y+=d.land?0:.32*Math.sin(Math.PI*t);this.player.rotation.y=d.a;this.player.userData.divePose(t,d.land);if(d.land&&t>=1){this.dive=null;this.player.userData.animate(0,0)}}
 update(dt){this.cooldown=Math.max(0,this.cooldown-dt);if(performance.now()>this.until)this.noteEl.style.display='none';if(!this.walking)return;let u=this.joy.x+(this.keys.has('right')?1:0)-(this.keys.has('left')?1:0),v=this.joy.y+(this.keys.has('gas')?1:0)-(this.keys.has('brake')?1:0);const len=Math.max(1,Math.hypot(u,v));u/=len;v/=len;const speed=this.run?4.25:1.75,dx=(Math.sin(this.yaw)*v-Math.cos(this.yaw)*u)*speed*dt,dz=(Math.cos(this.yaw)*v+Math.sin(this.yaw)*u)*speed*dt;const activeDive=!!this.dive;if(activeDive){this.diveStep(dt)}const ox=this.pos.x,oz=this.pos.z,n=Math.max(1,Math.ceil(Math.hypot(dx,dz)/.12));if(!activeDive)for(let i=0;i<n;i++)if(!walkStep(this.collision,this.pos,dx/n,dz/n,this.car)){walkStep(this.collision,this.pos,dx/n,0,this.car);walkStep(this.collision,this.pos,0,dz/n,this.car)}const d=Math.hypot(this.pos.x-ox,this.pos.z-oz);this.phase+=d*5.7;if(!activeDive){this.player.position.copy(this.pos);this.player.rotation.y=d>.0001?Math.atan2(this.pos.x-ox,this.pos.z-oz):this.player.rotation.y;this.player.visible=!this.first;this.player.userData.animate(this.phase,Math.min(1,d/Math.max(.001,dt)/1.4));}this.player.visible=!this.first;const f=new T.Vector3(Math.sin(this.yaw)*Math.cos(this.pitch),Math.sin(this.pitch),Math.cos(this.yaw)*Math.cos(this.pitch)),focus=this.pos.clone().add(new T.Vector3(0,1.45,0));if(this.first){this.camera.position.copy(this.pos).add(new T.Vector3(0,1.58,0));this.camera.lookAt(this.camera.position.clone().add(f))}else{const delta=f.clone().multiplyScalar(-3.7).add(new T.Vector3(0,.95,0));let t=1;for(let i=1;i<=16;i++){const c=focus.clone().addScaledVector(delta,i/16);if(blocked(this.collision,c.x,c.y-.12,c.z,.15,.25)){t=Math.max(.12,(i-1)/16);break}}this.camera.position.copy(focus).addScaledVector(delta,t);this.camera.lookAt(focus.clone().addScaledVector(f,1.1))}}
}
