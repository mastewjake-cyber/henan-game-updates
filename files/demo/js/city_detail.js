import * as THREE from 'three';
import {getDesign,upgradeSurface} from './facade_library.js';
// Keep every original footprint, height, road and collision shape.
export function sealBuildingMaterial(m){
 const name=(m.name||'').toLowerCase();
 if(!/^(facade_|glass_curtain|massing_|roof(?:_|$)|shop_|awning(?:_|$)|frame_metal(?:_|$)|glass_panel(?:_|$))/.test(name))return;
 m.side=THREE.DoubleSide;m.transparent=false;m.opacity=1;m.alphaTest=0;m.depthTest=true;m.depthWrite=true;
 if('transmission'in m)m.transmission=0;
 if(/^glass_panel/.test(name)){
   // Existing balcony geometry is retained, with smoked satin glass.
   m.color.setHex(0x779095);m.roughness=.36;m.metalness=.08;m.envMapIntensity=.5;
 }
 if(/^frame_metal/.test(name)){m.color.setHex(0x8e9290);m.roughness=.7;m.metalness=.18;}
 m.needsUpdate=true;
}
export function refineFacade(m){sealBuildingMaterial(m);upgradeSurface(m)}
// Preserve the original roof parapets, equipment, solar panels and roof outlines;
// do not add another random set of mechanical boxes on top.
export function roofDetails(group,lod){
 if(lod!==0)return 0;
 const batch=makeBatch(900,new THREE.MeshStandardMaterial({roughness:.85}));
 for(const e of exteriorWalls(group)){
   if(e.h<6||e.w<3||e.name==='shop_band'||batch.left<3)continue;
   batch.add(e,0,e.h-.16,.072,e.w,.25,.18,0x918b81);
   batch.add(e,0,e.h+.025,.055,e.w,.12,.32,0xd8d2c4);
   if(e.h>12)batch.add(e,0,e.h-.48,.042,e.w,.095,.10,0x696862);
 }
 batch.finish(group,'roof_cornices');
 return batch.count;
}

function exteriorWalls(group){
 const roofs=[],edges=[];
 group.traverse(o=>{
   if(!o.isMesh||!o.visible||Array.isArray(o.material))return;
   const name=o.material.name||'',g=o.geometry,p=g.attributes.position,uv=g.attributes.uv;
   if(!p)return;
   if(name==='roof'){
     const idx=g.index;
     for(let j=0;j+2<(idx?idx.count:p.count);j+=3){
       const a=idx?idx.getX(j):j,b=idx?idx.getX(j+1):j+1,c=idx?idx.getX(j+2):j+2;
       roofs.push([p.getX(a),p.getZ(a),p.getX(b),p.getZ(b),p.getX(c),p.getZ(c)]);
     }
   }
   if(!uv||!(name==='shop_band'||getDesign(name)))return;
   // Exporter stores each rectangular wall in four vertices with tile-aligned UVs.
   for(let i=0;i+3<p.count;i+=4){
     const x=p.getX(i),z=p.getZ(i),x2=p.getX(i+1),z2=p.getZ(i+1),dx=x2-x,dz=z2-z,w=Math.hypot(dx,dz),base=p.getY(i),h=p.getY(i+2);
     if(w<2.1||h-base<.35||Math.abs(p.getY(i+1)-base)>.025||Math.abs(p.getY(i+3)-h)>.025)continue;
     const a=uv.getX(i),b=uv.getX(i+1),v0=uv.getY(i),v1=uv.getY(i+2);
     if(Math.abs(b-a)<.001||Math.abs(v1-v0)<.001)continue;
     edges.push({name,w,x:(x+x2)/2,z:(z+z2)/2,x0:x,z0:z,dx,dz,base,h,nx:-dz/w,nz:dx/w,a,b,v0,v1});
   }
 });
 function inside(x,z){for(const [a,b,c,d,e,f]of roofs){if(x<Math.min(a,c,e)||x>Math.max(a,c,e)||z<Math.min(b,d,f)||z>Math.max(b,d,f))continue;const u=(c-a)*(z-b)-(d-b)*(x-a),v=(e-c)*(z-d)-(f-d)*(x-c),r=(a-e)*(z-f)-(b-f)*(x-e);if(Math.min(u,v,r)>=0||Math.max(u,v,r)<=0)return true}return false}
 return edges.filter(e=>{
   const d=.55,front=inside(e.x+e.nx*d,e.z+e.nz*d),back=inside(e.x-e.nx*d,e.z-e.nz*d);
   if(front===back)return false;if(front){e.nx=-e.nx;e.nz=-e.nz}return true;
 });
}
function makeBatch(limit,material){
 const batch=new THREE.InstancedMesh(new THREE.BoxGeometry(),material,limit),m=new THREE.Matrix4(),color=new THREE.Color();let n=0;
 return {
  get count(){return n},get left(){return limit-n},
  add(e,u,y,d,w,h,depth,tint){if(n>=limit||w<=0||h<=0||depth<=0)return;
   m.set(e.nz*w,0,e.nx*depth,e.x+e.nz*u+e.nx*d,0,h,0,y,-e.nx*w,0,e.nz*depth,e.z-e.nx*u+e.nz*d,0,0,0,1);
   batch.setMatrixAt(n,m);batch.setColorAt(n++,color.set(tint));
  },
  finish(group,name){batch.count=n;if(n){batch.name=name;batch.instanceMatrix.needsUpdate=true;batch.instanceColor.needsUpdate=true;batch.computeBoundingSphere();batch.receiveShadow=true;group.add(batch)}else{batch.geometry.dispose();material.dispose();batch.dispose()}}
 };
}
export function streetFronts(group,lod){
 if(lod!==0)return;
 const edges=exteriorWalls(group);
 const masonry=makeBatch(3400,new THREE.MeshStandardMaterial({roughness:.79,metalness:.03,envMapIntensity:.22}));
 const glazing=makeBatch(750,new THREE.MeshStandardMaterial({roughness:.26,metalness:.19,envMapIntensity:.85}));
 const letters=[],uvs=[];
 const stores=['北岗胡辣汤','邻里便利','文化路烩面','老周车行','拐角水煎包','新鲜果铺','笔墨文具','邻里驿站'];
 const paints=['#a53f2d','#246e59','#35586b','#3e4550','#b0642c','#648053','#4e6382','#855a42'];
 const solid=(e,u,y,z,w,h,d,color)=>masonry.add(e,u,y,z,w,h,d,color);
 const glass=(e,u,y,z,w,h,d,color)=>glazing.add(e,u,y,z,w,h,d,color);
 // Real existing ground-floor commercial wall bands, with alternating widths and subtle profiles.
 for(const e of edges.filter(e=>e.name==='shop_band')){
   const seed=Math.abs(Math.round(e.x*13+e.z*37)),n=Math.max(1,Math.round(e.w/6.7)),s=(e.w-.18)/n;
   if(s<3.0)continue;
   for(let j=0;j<n&&masonry.left>34&&glazing.left>=4;j++){
     const u=(j+.5-n/2)*s,k=(seed+j*3)%8,stone=k%2?0xb7af9c:0xa7a8a2,metal=0x5b6261,shade=k===3?0x40545b:0x50666d;
     // structural mullions, kick plates, slightly recessed glazing and narrow sign board
     solid(e,u,1.48,.06,s-.07,2.95,.16,0x444b4c);
     for(const side of [-1,1]){
       solid(e,u+side*(s/2-.10),1.53,.18,.18,3.06,.30,stone);
       glass(e,u+side*(s*.25+.28),1.48,.20,s*.5-.86,2.04,.05,shade);
       solid(e,u+side*(s*.25+.28),.38,.22,s*.5-.83,.13,.23,stone);
       solid(e,u+side*(s*.25+.28),2.54,.21,s*.5-.83,.05,.10,metal);
       solid(e,u+side*(s*.25+.28),1.38,.24,.046,2.16,.045,0x9ca29e);
       glass(e,u+side*.39,1.26,.205,.74,2.40,.07,0x526265);
       solid(e,u+side*.12,1.18,.27,.045,.36,.10,0xcfbf9e);
       solid(e,u+side*.77,1.27,.25,.045,2.51,.06,metal);
     }
     solid(e,u,2.59,.23,1.56,.075,.22,metal);
     solid(e,u,3.13,.14,s-.09,.35,.28,stone);
     solid(e,u,3.76,.10,s-.06,.82,.22,0x404645);
     // vary awnings, never exceed the original footprint by a full metre
     if([0,2,4,5].includes(k)){
       solid(e,u,2.92,.43,s-.14,.09,.72,paints[k]);solid(e,u,2.86,.79,s-.14,.085,.05,0xd1c4ad);
     }
     if(k===0||k===2||k===4){
       for(let t=-3;t<=3;t++)solid(e,u+t*(s-.18)/7,2.805,.801,(s-.18)/7,.13,.046,t%2?paints[k]:0xf0dfbe);
     }
     const a=s/2-.065;
     for(const [t,h]of [[-a,3.37],[a,3.37],[a,4.14],[-a,3.37],[a,4.14],[-a,4.14]]){
       letters.push(e.x+e.nz*(u+t)+e.nx*.224,h,e.z-e.nx*(u+t)+e.nz*.224);
       uvs.push(t<0?.008:.992,1-(k+(h<4?.98:.02))/8);
     }
   }
 }
 // Insert small three-dimensional reveals/sills with exact UV coordinates. The original
 // balcony and AC geometry remains visible; no extra giant glass panels over the wall.
 for(let floor=0;floor<5;floor++)for(const e of edges){
   if(masonry.left<6)break;
   const d=getDesign(e.name);if(!d||e.name==='shop_band')continue;
   const [u0,y0,u1,y1]=d.wins,vmin=1-y1,vmax=1-y0,lo=Math.min(e.a,e.b),hi=Math.max(e.a,e.b);
   const v=floor+Math.ceil(Math.min(e.v0,e.v1)),f0=(v+vmin-e.v0)/(e.v1-e.v0),f1=(v+vmax-e.v0)/(e.v1-e.v0);
   if(f0<.001||f1>.999)continue;
   const midY=e.base+(e.h-e.base)*(f0+f1)/2,hh=(e.h-e.base)*(f1-f0);
   if(hh<.6||hh>3.1)continue;
   const trim=d.frame,period=Math.abs(e.w/(e.b-e.a));
   if(period<1.6||period>7.5)continue;
   const pos=u=>{const f=(u-e.a)/(e.b-e.a);return (e.x0+e.dx*f-e.x)*e.nz-(e.z0+e.dz*f-e.z)*e.nx;};
   for(let tile=Math.floor(lo);tile<Math.ceil(hi)&&masonry.left>=6;tile++){
     if(tile+u0<lo+.008||tile+u1>hi-.008)continue;
     const q0=pos(tile+u0),q1=pos(tile+u1),u=(q0+q1)/2,ww=Math.abs(q1-q0);
     if(!d.glass&&floor<4&&ww>1.25&&masonry.left>=14&&(tile+floor*2)%5===0){
       // Projecting balcony slab and metal balustrade.
       const y=midY-hh/2-.18;
       solid(e,u,y,.38,ww+.32,.14,.8,0xb6b3aa);
       solid(e,u,y+.88,.75,ww+.29,.065,.065,0x505e62);
       for(const t of [-1,1])solid(e,u+t*(ww+.21)/2,y+.88,.38,.06,.06,.76,0x505e62);
       for(let i=-2;i<=2;i++)solid(e,u+i*(ww+.21)/4,y+.45,.75,.048,.84,.048,0x596669);
     }
     if(d.glass){solid(e,u,midY-hh/2,.055,ww+.04,.052,.11,trim);continue}
     // subtle wall-depth relief; lower and upper frame profiles follow the texture.
     solid(e,u,midY-hh/2-.025,.082,ww+.12,.09,.22,trim);
     solid(e,u,midY+hh/2,.043,ww+.025,.050,.095,trim);
     for(const side of [-1,1])solid(e,u+side*ww/2,midY,.036,.048,hh,.077,trim);
   }
 }
 masonry.finish(group,'architecture_reveals');glazing.finish(group,'architecture_shop_glass');
 if(letters.length){
   const c=document.createElement('canvas');c.width=768;c.height=1024;const ctx=c.getContext('2d');
   ctx.textAlign='center';ctx.textBaseline='middle';ctx.font='bold 72px sans-serif';
   stores.forEach((s,i)=>{const y=i*128;ctx.fillStyle=paints[i];ctx.fillRect(0,y,768,128);ctx.fillStyle='#efe8d2';ctx.fillRect(7,y+7,754,2);ctx.fillRect(7,y+119,754,2);ctx.fillText(s,384,y+65,710)});
   const map=new THREE.CanvasTexture(c);map.colorSpace=THREE.SRGBColorSpace;map.anisotropy=4;
   const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(letters,3));g.setAttribute('uv',new THREE.Float32BufferAttribute(uvs,2));
   group.add(new THREE.Mesh(g,new THREE.MeshBasicMaterial({map,side:THREE.DoubleSide})));
 }
}
