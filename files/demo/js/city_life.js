import * as T from 'three';
import {Vec3} from '../../physics/src/math-utils.js';
import {Layers} from '../../physics/src/collision-system.js';
import {STORES} from './life_locations.js';

export const NAMES=['北岗胡辣汤','邻里便利','文化路烩面','老周车行','拐角水煎包','新鲜果铺','笔墨文具','邻里驿站'];
export const GOODS=[['胡辣汤',6,'水煎包',4],['矿泉水',2,'面包',5],['烩面',16,'凉菜',5],['车铃',10,'雨衣',18],['水煎包',5,'油馍头',3],['苹果',8,'香蕉',6],['笔记本',5,'签字笔',3],['纸箱',3,'胶带',4]];
const PALETTE=[0x9c3829,0x167267,0x234965,0x344153,0xad5227,0x487243,0x375885,0x925336];
const SAVE='henan-city-life-v020';
const bound=(v,a,b)=>Math.max(a,Math.min(b,v));
const dist=(a,b)=>Math.hypot(a.x-b.x,a.z-b.z);
const fresh=()=>({cash:100,items:{},completed:0,job:null});
export function restoreProgress(storage){
  try{
    const v=JSON.parse(storage.getItem(SAVE));
    if(!v||!Number.isSafeInteger(v.cash)||v.cash<0||v.cash>1e8)return fresh();
    const d=fresh();d.cash=v.cash;d.completed=Number.isSafeInteger(v.completed)&&v.completed>=0?v.completed:0;
    for(const n of GOODS.flatMap(g=>[g[0],g[2]]))if(Number.isSafeInteger(v.items?.[n])&&v.items[n]>0)d.items[n]=Math.min(99999,v.items[n]);
    if(STORES.some(s=>s.id===v.job?.from)&&STORES.some(s=>s.id===v.job?.to)&&v.job.from!==v.job.to)d.job={from:v.job.from,to:v.job.to};
    return d;
  }catch{return fresh()}
}
export function buyItem(state,name,price){
  if(!Number.isSafeInteger(price)||price<1||state.cash<price)return false;
  state.cash-=price;state.items[name]=(state.items[name]||0)+1;return true;
}
export function assignJob(state,shop){
  if(state.job)return false;
  const targets=STORES.filter(s=>s.id!==shop.id).sort((a,b)=>dist(a,shop)-dist(b,shop));
  const destination=targets.find(s=>dist(s,shop)>55)||targets[0];
  if(!destination)return false;
  state.job={from:shop.id,to:destination.id};return true;
}
export function deliverJob(state,shop){
  if(state.job?.to!==shop.id)return false;
  state.cash+=35;state.completed++;state.job=null;return true;
}
// Swept small steps and local OBB checks. Buildings retain their original physics shapes.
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
    const leg=joint(root,side*.093,.88,0),knee=joint(leg,0,-.405,0);
    part(leg,'cyl',common.pants,0,-.2,0,.085,.41,.09);
    part(knee,'cyl',common.pants,0,-.185,0,.069,.37,.075);
    part(knee,'box',common.shoe,0,-.41,.054,.14,.105,.27);
    part(knee,'box',common.white,0,-.458,.054,.142,.025,.27);
    legs.push({leg,knee});
  }
  root.userData.animate=(phase,motion)=>{
    body.position.y=.92+Math.abs(Math.sin(phase))*.03*motion;
    for(let i=0;i<2;i++){
      const s=Math.sin(phase+i*Math.PI)*motion;
      legs[i].leg.rotation.x=s*.47;legs[i].knee.rotation.x=Math.max(0,-s)*.58;
      arms[i].rotation.x=-s*.48;
    }
  };
  return root;
}
function box(root,mat,x,y,z,w,h,d){return part(root,'box',mat,x,y,z,w,h,d)}
function labelTexture(text,color='#183e48'){
  const c=document.createElement('canvas');c.width=512;c.height=128;
  const ctx=c.getContext('2d');ctx.fillStyle=color;ctx.fillRect(0,0,512,128);ctx.fillStyle='#fff4d9';ctx.font='bold 60px sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(text,256,64,480);
  const tex=new T.CanvasTexture(c);tex.colorSpace=T.SRGBColorSpace;return tex;
}
function roomFor(shop){
  const scene=new T.Scene();scene.background=new T.Color(0xcfcebd);
  scene.add(new T.HemisphereLight(0xfff1de,0x746e60,2.1));
  const light=new T.DirectionalLight(0xffe6cc,1.3);light.position.set(-2,6,-3);scene.add(light);
  const material=(color)=>new T.MeshStandardMaterial({color,roughness:.86});
  const wall=material(0xd7d3c4),floor=material(0xc5c5b7),accent=material(PALETTE[shop.kind]),wood=material(0x8d6743),black=material(0x273b42);
  box(scene,floor,0,-.06,0,8,.12,10);
  // Align seams with tile joints; no overlapping coplanar faces.
  for(let i=-4;i<=4;i++)box(scene,black,i,.006,0,.012,.01,9.98);
  for(let i=-5;i<=5;i++)box(scene,black,0,.006,i,7.98,.01,.012);
  box(scene,wall,-4,1.5,0,.15,3,10);box(scene,wall,4,1.5,0,.15,3,10);
  box(scene,wall,0,1.5,5,8,3,.15);box(scene,wall,0,1.5,-5,8,3,.15);
  box(scene,wall,0,3.04,0,8,.08,10);
  box(scene,accent,0,1.05,2.7,3.9,1.1,.8);box(scene,wood,0,1.65,2.7,4.05,.10,.95);
  box(scene,black,1.2,1.84,2.7,.35,.28,.25);
  const goodsMats=[0xc68a42,0x5c936d,0xc3b99a,0x966270].map(material);
  for(const x of [-3.35,3.35]){
    box(scene,wood,x,1.1,.05,.65,2.2,4.8);
    for(let j=0;j<4;j++){
      box(scene,black,x,.32+j*.52,.05,.76,.045,4.8);
      for(let k=0;k<8;k++){box(scene,goodsMats[(j+k)%4],x,.48+j*.52,-1.95+k*.54,.47,.28,.36)}
    }
  }
  const exitMat=material(0x35585a);box(scene,exitMat,0,1.1,-4.88,1.45,2.2,.11);box(scene,wood,.55,1.05,-4.77,.12,.12,.12);
  for(const [txt,z,y,rot] of [[NAMES[shop.kind],4.88,2.1,Math.PI],['出口',-4.77,2.55,0]]){
    const map=labelTexture(txt);const g=new T.PlaneGeometry(txt==='出口'?1.1:3.3,txt==='出口'?.30:.83);const m=new T.Mesh(g,new T.MeshBasicMaterial({map,side:T.DoubleSide}));m.position.set(0,y,z);m.rotation.y=rot;scene.add(m);
  }
  const clerk=person(PALETTE[shop.kind]);clerk.position.set(0,0,3.6);clerk.rotation.y=Math.PI;scene.add(clerk);
  return scene;
}
function disposeRoom(scene){
  const mats=new Set(),geos=new Set();
  scene?.traverse(o=>{if(!o.isMesh)return;if(!Object.values(shapes).includes(o.geometry))geos.add(o.geometry);
    if(!Object.values(common).includes(o.material))mats.add(o.material)
  });for(const m of mats){m.map?.dispose();m.dispose()}for(const g of geos)g.dispose();
}
function roomBlocked(x,z){return Math.abs(x)>3.48||z>2.05||z< -4.55||(Math.abs(x)>2.65&&z> -2.42&&z<2.48);}

export class CityLife{
  constructor({scene,renderer,camera,collision,car,vehicle,keys,ready,resetCar}){
    Object.assign(this,{scene,renderer,camera,collision,car,vehicle,keys,ready,resetCar});
    this.mode='drive';this.first=false;this.pos=new T.Vector3();this.yaw=0;this.pitch=0;this.phase=0;this.motion=0;
    this.joy={x:0,y:0};this.run=false;this.room=null;this.shop=null;this.panelOpen=false;this.progress=restoreProgress({getItem:k=>localStorage.getItem(k)});
    this.player=person(0x386577);this.player.visible=false;scene.add(this.player);
    this.npcs=Array.from({length:6},(_,i)=>{const model=person([0x92614d,0x505e83,0x8a864e,0x6a6b63,0x367a70,0x7d526c][i]);model.visible=false;scene.add(model);return {model,site:null,phase:i*2,direction:1,offset:0}});
    const markerMat=new T.MeshBasicMaterial({color:0x54d6b3,transparent:true,opacity:.85,side:T.DoubleSide,depthWrite:false});
    const geom=new T.RingGeometry(.58,.78,24);
    this.markers=STORES.map(s=>{const ring=new T.Mesh(geom,markerMat);ring.rotation.x=-Math.PI/2;ring.position.set(s.x,.035,s.z);ring.visible=false;scene.add(ring);return {ring,s}});
    this.mountUI();this.refresh();
  }
  save(){try{localStorage.setItem(SAVE,JSON.stringify(this.progress));return true}catch{return false}}
  note(text){this.message=text;this.messageUntil=performance.now()+3300;this.refresh()}
  nearest(p=this.mode==='drive'?this.car.position:this.pos){return STORES.reduce((a,s)=>!a||dist(s,p)<dist(a,p)?s:a,null)}
  get worldPosition(){return this.mode==='walk'?this.pos:this.mode==='shop'?this.shop:this.car.position}
  get walking(){return this.mode!=='drive'}
  clearInput(){this.keys.clear();this.joy.x=this.joy.y=0;this.run=false;this.knob.style.transform='translate(0px,0px)';this.runButton.classList.remove('life-held')}
  mountUI(){
    const style=document.createElement('style');style.textContent=`
#life-stat{position:fixed;top:52px;left:8px;max-width:min(65vw,480px);background:#121c25dc;border:1px solid #ffffff22;border-radius:10px;color:#fff;padding:7px 10px;font:12px/1.44 sans-serif;pointer-events:none;z-index:6}
#life-primary{position:fixed;right:13px;bottom:100px;display:flex;flex-direction:column;align-items:flex-end;gap:8px;z-index:7}
#life-primary button{font-size:15px;min-width:76px;min-height:43px;background:#1a2934e8;border:1px solid #ffffff30;color:#fff}
#life-primary button.life-action{background:#16785f}
#life-joy{position:fixed;bottom:22px;left:25px;width:116px;height:116px;border:1px solid #ffffff55;border-radius:50%;background:#13202c88;touch-action:none;z-index:8;display:none}
#life-knob{position:absolute;left:35px;top:35px;width:44px;height:44px;border-radius:50%;background:#e5e9e9aa;pointer-events:none}
#life-run{position:fixed;bottom:23px;right:19px;width:66px;height:66px;border-radius:50%;display:none;background:#20384fe0;border:1px solid #ffffff55;z-index:8}
#life-run.life-held{background:#228765}
#life-panel{position:fixed;inset:0;background:#111b26a6;z-index:30;display:none;align-items:center;justify-content:center;touch-action:none}
#life-panel>section{width:min(88vw,440px);max-height:88vh;overflow:auto;background:#182732;border:1px solid #53656e;border-radius:18px;padding:18px;color:#fff;box-shadow:0 12px 40px #0006;font:14px/1.4 sans-serif}
#life-panel h2{margin:0 0 8px;font-size:21px}
#life-panel button{padding:10px 12px;margin:6px 0;background:#2c4453;border:1px solid #7d969544;width:100%;text-align:left}
#life-panel button:disabled{opacity:.42}
#life-panel button.life-close{background:#16785f;text-align:center}
@media (max-width:560px) and (orientation:portrait){#life-primary{bottom:165px}#life-stat{top:72px}#life-joy{left:15px;width:105px;height:105px}#life-knob{left:30px;top:30px}}
`;document.head.append(style);
    const mk=(tag,id,parent=document.body)=>{const e=document.createElement(tag);e.id=id;parent.append(e);return e};
    this.stat=mk('div','life-stat');const primary=mk('div','life-primary');
    this.action=mk('button','life-action',primary);this.action.className='life-action';this.action.onclick=()=>this.interact();
    this.bag=mk('button','life-bag',primary);this.bag.textContent='背包';this.bag.onclick=()=>this.inventory();
    this.joyEl=mk('div','life-joy');this.knob=mk('div','life-knob',this.joyEl);
    this.runButton=mk('button','life-run');this.runButton.textContent='跑';
    this.overlay=mk('div','life-panel');this.card=mk('section','life-card',this.overlay);
    let touch=null;
    const joystick=e=>{const r=this.joyEl.getBoundingClientRect(),dx=e.clientX-r.left-r.width/2,dy=e.clientY-r.top-r.height/2,limit=r.width*.36,d=Math.hypot(dx,dy),k=d>limit?limit/d:1;this.joy.x=dx*k/limit;this.joy.y=-dy*k/limit;this.knob.style.transform='translate('+dx*k+'px,'+dy*k+'px)'};
    this.joyEl.onpointerdown=e=>{if(touch!==null)return;e.preventDefault();touch=e.pointerId;this.joyEl.setPointerCapture(touch);joystick(e)};
    this.joyEl.onpointermove=e=>{if(e.pointerId===touch)joystick(e)};
    this.joyEl.onpointerup=this.joyEl.onpointercancel=this.joyEl.onlostpointercapture=e=>{if(e.pointerId!==touch)return;touch=null;this.joy.x=this.joy.y=0;this.knob.style.transform='translate(0px,0px)'};
    this.runButton.onpointerdown=e=>{e.preventDefault();this.runButton.setPointerCapture(e.pointerId);this.run=true;this.runButton.classList.add('life-held')};
    this.runButton.onpointerup=this.runButton.onpointercancel=this.runButton.onlostpointercapture=()=>{this.run=false;this.runButton.classList.remove('life-held')};
    const canvas=this.renderer.domElement;let look=null,lx=0,ly=0;
    canvas.addEventListener('pointerdown',e=>{if(!this.walking||this.panelOpen||look!==null)return;look=e.pointerId;lx=e.clientX;ly=e.clientY;canvas.setPointerCapture(look)});
    canvas.addEventListener('pointermove',e=>{if(e.pointerId!==look||!this.walking||this.panelOpen)return;this.yaw-= (e.clientX-lx)*.005;this.pitch=bound(this.pitch-(e.clientY-ly)*.003,-.65,.65);lx=e.clientX;ly=e.clientY});
    const release=e=>{if(e.pointerId===look)look=null};
    for(const event of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(event,release);
    addEventListener('keydown',e=>{if(e.repeat)return;if(e.key.toLowerCase()==='e')this.interact();if(e.key==='Shift')this.run=true;if(e.key==='Escape')this.closePanel()});
    addEventListener('keyup',e=>{if(e.key==='Shift')this.run=false});
    addEventListener('blur',()=>this.clearInput());document.addEventListener('visibilitychange',()=>this.clearInput());
  }
  setMode(mode){
    this.mode=mode;const walking=this.walking;this.clearInput();
    document.getElementById('drive').style.display=walking?'none':'flex';
    document.getElementById('bar').style.bottom=walking?'153px':'100px';
    this.joyEl.style.display=walking?'block':'none';this.runButton.style.display=walking?'block':'none';
    this.vehicle.visible=true;this.player.visible=mode==='walk'&&!this.first;this.refresh();
  }
  toggleView(){if(!this.walking)return false;this.first=!this.first;this.player.visible=this.mode==='walk'&&!this.first;if(this.indoorPlayer)this.indoorPlayer.visible=!this.first;return true}
  reset(){this.closePanel();if(this.room){disposeRoom(this.room);this.room=null;this.indoorPlayer=null;this.shop=null}this.setMode('drive');this.resetCar()}
  interact(){
    if(!this.ready()||this.panelOpen)return;
    if(this.mode==='drive'){
      if(Math.abs(this.car.speedKmh)>2){this.note('先停车，再下车');return}
      const p=exitSpot(this.collision,this.car);if(!p){this.note('这里太窄，换个位置停车');return}
      this.pos.copy(p);this.yaw=this.car.quat.yaw();this.pitch=0;this.first=false;this.setMode('walk');this.note('左侧摇杆移动，拖动空白区域看向四周');return;
    }
    if(this.mode==='shop'){
      if(this.pos.z< -3){this.leaveShop();return}
      if(this.pos.z> .55&&Math.abs(this.pos.x)<2.6){this.shopMenu();return}
      this.note('靠近柜台购买，走到门口离开');return;
    }
    const s=this.nearest();if(s&&dist(s,this.pos)<2.7&&Math.abs(this.pos.y)<1){
      this.enterShop(s);return
    }
    if(dist(this.pos,this.car.position)<3.7&&Math.abs(this.pos.y-this.car.position.y)<2){this.setMode('drive');this.note('已上车');return}
    this.note('靠近汽车或绿色商铺入口');
  }
  enterShop(s){
    this.outside=this.pos.clone();this.outsideYaw=this.yaw;this.shop=s;this.room=roomFor(s);
    this.indoorPlayer=person(0x386577);this.room.add(this.indoorPlayer);
    this.pos.set(0,0,-3.65);this.yaw=0;this.pitch=0;this.setMode('shop');this.indoorPlayer.visible=!this.first;
    this.note('走到柜台前，点击交易');
  }
  leaveShop(){
    this.closePanel();disposeRoom(this.room);this.room=null;this.indoorPlayer=null;
    this.pos.copy(this.outside);this.yaw=this.outsideYaw;this.shop=null;this.setMode('walk');this.note('已离开商铺');
  }
  openPanel(title,description){
    this.clearInput();this.panelOpen=true;this.card.replaceChildren();let h=document.createElement('h2');h.textContent=title;this.card.append(h);
    let p=document.createElement('div');p.textContent=description;this.card.append(p);
    this.overlay.style.display='flex';
  }
  option(text,fn,disabled=false,close=false){let b=document.createElement('button');b.textContent=text;b.disabled=disabled;b.onclick=fn;if(close)b.className='life-close';this.card.append(b)}
  closePanel(){this.panelOpen=false;this.overlay.style.display='none';this.clearInput()}
  shopMenu(){
    const s=this.shop,g=GOODS[s.kind];this.openPanel(NAMES[s.kind],'余额 ¥'+this.progress.cash+' · 商品与跑腿业务');
    for(let i=0;i<g.length;i+=2)this.option(g[i]+'　¥'+g[i+1],()=>{if(buyItem(this.progress,g[i],g[i+1])){this.save();this.note('已购买 '+g[i]);this.shopMenu()}},this.progress.cash<g[i+1]);
    if(!this.progress.job)this.option('领取送货任务　奖励 ¥35',()=>{if(assignJob(this.progress,s)){this.save();this.closePanel();this.note('已领取包裹，前往目标店铺')}});
    else if(this.progress.job.to===s.id)this.option('交付包裹　领取 ¥35',()=>{if(deliverJob(this.progress,s)){this.save();this.closePanel();this.note('送货完成 +¥35')}});
    else this.option('已有配送任务，请前往目的地',()=>{},true);
    this.option('返回店内',()=>this.closePanel(),false,true)
  }
  inventory(){
    this.openPanel('背包','余额 ¥'+this.progress.cash+' · 已完成配送 '+this.progress.completed+' 次');
    for(const [n,q] of Object.entries(this.progress.items))this.option(n+' × '+q,()=>{},true)
    if(this.progress.job)this.option('配送包裹 × 1',()=>{},true)
    if(!Object.keys(this.progress.items).length&&!this.progress.job)this.option('暂无物品',()=>{},true)
    this.option('关闭',()=>this.closePanel(),false,true)
  }
  refresh(){
    if(!this.stat)return;
    const p=this.worldPosition,near=this.nearest(p),job=this.progress.job&&STORES.find(s=>s.id===this.progress.job.to),goal=job||near;
    let direction='';if(goal){const a=Math.atan2(goal.x-p.x,goal.z-p.z);const names=['南','东南','东','东北','北','西北','西','西南'];direction=names[(Math.round(a/(Math.PI/4))+8)%8];const h=this.mode==='drive'?this.car.quat.yaw():this.yaw,delta=Math.atan2(Math.sin(a-h),Math.cos(a-h));if(this.mode!=='shop')direction+=' · '+(['↑','↖','←','↙','↓','↘','→','↗'][(Math.round(delta/(Math.PI/4))+8)%8])}
    const remaining=this.messageUntil>performance.now()?this.message:'';
    this.stat.textContent='¥'+this.progress.cash+' · '+(this.mode==='drive'?'驾驶':this.mode==='shop'?NAMES[this.shop?.kind]:'步行')+(goal?' · '+(job?'配送至 ':'最近商铺 ')+NAMES[goal.kind]+' '+Math.round(dist(goal,p))+'m '+direction:'')+(remaining?'\n'+remaining:'');this.stat.style.whiteSpace='pre-line';
    this.action.textContent=this.mode==='drive'?'下车':this.mode==='shop'?(this.pos.z< -3?'离店':this.pos.z>.55&&Math.abs(this.pos.x)<2.6?'交易':'交互'):near&&dist(near,this.pos)<2.7&&Math.abs(this.pos.y)<1?'进店':dist(this.pos,this.car.position)<3.7?'上车':'交互';
  }
  move(dt){
    if(!this.walking||this.panelOpen){this.motion=0;return}
    let u=this.joy.x+(this.keys.has('right')?1:0)-(this.keys.has('left')?1:0),v=this.joy.y+(this.keys.has('gas')?1:0)-(this.keys.has('brake')?1:0);
    let len=Math.hypot(u,v);if(len>1){u/=len;v/=len;len=1}
    const speed=this.run?4.25:1.75,dx=(Math.sin(this.yaw)*v-Math.cos(this.yaw)*u)*speed*dt,dz=(Math.cos(this.yaw)*v+Math.sin(this.yaw)*u)*speed*dt;
    const ox=this.pos.x,oz=this.pos.z;
    if(len>.02){
      if(this.mode==='shop'){
        if(!roomBlocked(this.pos.x+dx,this.pos.z))this.pos.x+=dx;
        if(!roomBlocked(this.pos.x,this.pos.z+dz))this.pos.z+=dz
      }else{
        const n=Math.max(1,Math.ceil(Math.hypot(dx,dz)/.16));
        for(let i=0;i<n;i++){if(!walkStep(this.collision,this.pos,dx/n,dz/n,this.car)){walkStep(this.collision,this.pos,dx/n,0,this.car);walkStep(this.collision,this.pos,0,dz/n,this.car)}}
      }
    }
    const distance=Math.hypot(this.pos.x-ox,this.pos.z-oz);this.motion=distance>1e-4?Math.min(1,distance/Math.max(.001,dt)/1.4):0;this.phase+=distance*5.7;
  }
  updateNPC(dt,p){
    this.npcClock=(this.npcClock||0)+dt;
    if(this.npcClock>.5){this.npcClock=0;const sites=STORES.filter(s=>dist(p,s)<85).sort((a,b)=>dist(a,p)-dist(b,p)).slice(0,6);
      this.npcs.forEach((n,i)=>{const s=sites[i];if(n.site?.id!==s?.id){n.site=s;n.offset=0;n.model.visible=!!s;if(s)n.model.position.set(s.x,0,s.z);if(s&&blocked(this.collision,s.x,0,s.z))n.model.visible=false}})
      for(const {ring,s} of this.markers)ring.visible=dist(p,s)<100;
    }
    for(const n of this.npcs){
      if(!n.site||!n.model.visible)continue;
      const s=n.site,a=s.yaw+Math.PI/2,step=n.direction*.75*dt;
      if(Math.abs(n.offset+step)>5||!walkStep(this.collision,n.model.position,Math.sin(a)*step,Math.cos(a)*step)){n.direction*=-1;n.model.userData.animate(n.phase,0)}
      else{n.offset+=step;n.phase+=Math.abs(step)*5.7;n.model.rotation.y=a+(n.direction<0?Math.PI:0);n.model.userData.animate(n.phase,.55)}
    }
  }
  update(dt){
    if(this.walking){
      this.move(dt);const model=this.mode==='shop'?this.indoorPlayer:this.player;
      model.position.copy(this.pos);model.rotation.y=this.yaw;model.visible=!this.first;model.userData.animate(this.phase,this.motion);
      const forward=new T.Vector3(Math.sin(this.yaw)*Math.cos(this.pitch),Math.sin(this.pitch),Math.cos(this.yaw)*Math.cos(this.pitch));
      const focus=this.pos.clone().add(new T.Vector3(0,1.45,0));
      if(this.first){this.camera.position.copy(this.pos).add(new T.Vector3(0,1.58,0));this.camera.lookAt(this.camera.position.clone().add(forward))}
      else{
        const want=focus.clone().addScaledVector(forward,-3.7).add(new T.Vector3(0,.95,0)),d=want.clone().sub(focus);
        let t=1;
        for(let i=1;i<=16;i++){const c=focus.clone().addScaledVector(d,i/16);
          if(this.mode==='shop'?Math.abs(c.x)>3.8||Math.abs(c.z)>4.8||c.y>2.9||c.y<.15:blocked(this.collision,c.x,c.y-.12,c.z,.15,.25)){t=Math.max(.12,(i-1)/16);break}}
        this.camera.position.copy(focus).addScaledVector(d,t);
        this.camera.lookAt(focus.clone().addScaledVector(forward,1.1));
      }
    }
    if(this.mode!=='shop')this.updateNPC(dt,this.worldPosition);
    this.uiClock=(this.uiClock||0)+dt;if(this.uiClock>.2){this.uiClock=0;this.refresh()}
  }
  get renderScene(){return this.room||this.scene}
}
