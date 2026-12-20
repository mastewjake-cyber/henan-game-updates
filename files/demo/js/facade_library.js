import * as THREE from 'three';
/* Original architectural tile library. All textures generated off-line/in memory.
   UV spans are preserved: about 3.6 m horizontally and 3 m vertically. */
const designs={
  facade_residential:{wall:[177,164,143],frame:'#b6b5ad',wins:[.21,.23,.79,.74],tile:'brick',sashes:2},
  facade_residential2:{wall:[186,177,162],frame:'#596066',wins:[.23,.20,.77,.71],tile:'panel',sashes:2},
  facade_residential3:{wall:[164,138,121],frame:'#b1aaa0',wins:[.20,.22,.80,.72],tile:'brick',sashes:3},
  facade_residential4:{wall:[196,183,158],frame:'#777c7d',wins:[.26,.19,.74,.72],tile:'stone',sashes:2},
  facade_low:{wall:[189,185,173],frame:'#666b65',wins:[.16,.22,.84,.72],tile:'panel',sashes:3},
  facade_low2:{wall:[164,159,148],frame:'#6e716d',wins:[.16,.21,.84,.71],tile:'brick',sashes:3},
  facade_hospital:{wall:[207,210,207],frame:'#66767b',wins:[.11,.22,.89,.73],tile:'panel',sashes:3},
  facade_commercial:{wall:[167,174,175],frame:'#6f7d83',wins:[.035,.10,.965,.91],tile:'stone',sashes:3,glass:true},
  facade_commercial2:{wall:[170,177,178],frame:'#929b9b',wins:[.045,.085,.955,.92],tile:'stone',sashes:2,glass:true},
  glass_curtain:{wall:[125,141,148],frame:'#87959a',wins:[.018,.035,.982,.965],tile:'panel',sashes:3,glass:true},
  glass_curtain2:{wall:[140,149,154],frame:'#a1a7a5',wins:[.022,.05,.978,.95],tile:'panel',sashes:2,glass:true}
};
export function getDesign(name){return designs[name.replace(/_far$/,'')]}
const canvases=new Map();
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function randFactory(seed){let n=seed>>>0;return ()=>{n=(Math.imul(n,1664525)+1013904223)>>>0;return n/4294967296}}
function seedFor(s){let n=2166136261;for(let i=0;i<s.length;i++)n=Math.imul(n^s.charCodeAt(i),16777619);return n>>>0;}
function rgb(c){return 'rgb('+c.map(v=>Math.round(clamp(v,0,255))).join(',')+')'}
function surface(size,rgbBase,rand,contrast){
 const canvas=document.createElement('canvas');canvas.width=canvas.height=size;
 const c=canvas.getContext('2d'),im=c.createImageData(size,size);
 for(let y=0;y<size;y++)for(let x=0;x<size;x++){
   const off=(y*size+x)*4;
   // Fine mineral grain and gentle cloudy staining; variation stays subtle.
   const cloud=Math.sin(x*.019+Math.sin(y*.037))*Math.cos(y*.024+x*.009)*contrast*.24;
   const shift=(rand()-.5)*contrast+cloud;
   for(let k=0;k<3;k++)im.data[off+k]=clamp(rgbBase[k]+shift,0,255);
   im.data[off+3]=255;
 }
 c.putImageData(im,0,0);c.scale(size/512,size/512);
 return {canvas,c};
}
function line(c,x0,y0,x1,y1,color,w=1){c.strokeStyle=color;c.lineWidth=w;c.beginPath();c.moveTo(x0,y0);c.lineTo(x1,y1);c.stroke();}
function shade(c,x,y,w,h,top,bottom){const grad=c.createLinearGradient(x,y,x,y+h);grad.addColorStop(0,top);grad.addColorStop(1,bottom);c.fillStyle=grad;c.fillRect(x,y,w,h)}
function facadeCanvas(name,size){
 const seed=seedFor(name),r=randFactory(seed),d=designs[name],{canvas,c}=surface(size,d.wall,r,d.glass?9:15);
 // Realistic tile or panel spacing, no strongly contrasting checkerboard.
 const sx=d.tile==='brick'?64:d.tile==='stone'?128:256,sy=d.tile==='brick'?24:d.tile==='stone'?64:128;
 for(let y=0;y<512;y+=sy){
   const stagger=d.tile==='brick'&&Math.round(y/sy)%2?sx/2:0;
   for(let x=-sx;x<512;x+=sx){
     const n=(r()-.5)*8;c.fillStyle=n>0?'rgba(255,255,255,'+n/255+')':'rgba(32,26,18,'+(-n)/128+')';c.fillRect(x+stagger,y,sx,sy);
     line(c,x+stagger,y,x+stagger,y+sy,'rgba(70,65,58,.12)',1);
   }
   line(c,0,y,512,y,'rgba(63,57,51,.13)',1.3);
   line(c,0,y+1.6,512,y+1.6,'rgba(255,255,255,.16)',1);
 }
 // shallow floor slab line and patchy water streaks
 shade(c,0,488,512,24,'rgba(48,38,26,0)','rgba(55,46,39,.19)');
 if(!d.glass)for(let k=0;k<24;k++){let x=r()*512,w=1+r()*7,y=r()*512,h=8+r()*60;shade(c,x,y,w,h,'rgba(55,52,43,.13)','rgba(55,52,43,0)')}
 const [x0,y0,x1,y1]=d.wins.map(v=>v*512),w=x1-x0,h=y1-y0;
 // Inset opening, reveal and recessed rubber gasket.
 c.fillStyle='rgba(35,31,26,.42)';c.fillRect(x0-5,y0-4,w+10,h+11);
 c.fillStyle=d.frame;c.fillRect(x0,y0,w,h);
 const border=d.glass?6:9;
 c.fillStyle='#41474a';c.fillRect(x0+border-2,y0+border-2,w-border*2+4,h-border*2+4);
 const paneWidth=(w-border*2)/d.sashes;
 for(let j=0;j<d.sashes;j++){
   const x=x0+border+j*paneWidth+2,pw=paneWidth-4,y=y0+border,ph=h-border*2;
   let t=r();shade(c,x,y,pw,ph,rgb([76+23*t,99+21*t,113+22*t]),rgb([35+15*t,47+17*t,55+19*t]));
   c.save();c.beginPath();c.rect(x,y,pw,ph);c.clip();
   // Blurred reflected sky/horizon and softly reflected neighboring building.
   shade(c,x,y+ph*.22,pw,ph*.25,'rgba(192,213,220,.07)','rgba(193,211,217,.23)');
   c.fillStyle='rgba(27,39,47,.17)';c.fillRect(x+pw*.66,y+ph*.56,pw*.34,ph*.44);
   if(!d.glass){
     if((seed+j)%3!==0){
       const cw=pw*(.18+r()*.24);shade(c,x,y,cw,ph,'rgba(202,198,181,.60)','rgba(105,107,103,.48)');
       for(let at=x+3;at<x+cw;at+=5)line(c,at,y,at,y+ph,'rgba(69,70,69,.15)',1.3);
     }
     if(j===0&&seed%3===0){const bh=ph*.4;c.fillStyle='rgba(183,182,170,.20)';c.fillRect(x,y,pw,bh);for(let z=y;z<y+bh;z+=7)line(c,x,z,x+pw,z,'rgba(141,150,151,.21)',1.1);}
   }else{
     // Vertical blind strips and a subtle horizontal slab reflection, not a painted white diagonal.
     for(let q=x+10;q<x+pw;q+=16)line(c,q,y,q,y+ph,'rgba(184,197,201,.09)',1.5);
   }
   c.restore();
 }
 for(let j=1;j<d.sashes;j++){const x=x0+border+j*paneWidth;c.fillStyle=d.frame;c.fillRect(x-3,y0+border,6,h-border*2);line(c,x-3,y0+border,x-3,y1-border,'rgba(255,255,255,.27)',1);}
 if(!d.glass){c.fillStyle=d.frame;c.fillRect(x0+border,y0+h*.55,w-2*border,6);c.fillStyle='#8c8d82';c.fillRect(x0-6,y1,w+12,9);line(c,x0-6,y1,x1+6,y1,'rgba(255,255,255,.40)',2)}
 else{c.fillStyle='rgba(158,174,181,.22)';c.fillRect(x0+border,y0+h*.51,w-2*border,5)}
 line(c,x0,y0,x1,y0,'rgba(255,255,255,.31)',1.8);line(c,x0,y0,x0,y1,'rgba(255,255,255,.13)',1.2);
 return canvas;
}
function roadCanvas(kind,size){
 const base={asphalt:[63,65,65],roof:[116,116,111],sidewalk:[158,153,140],concrete:[147,146,139],ground:[119,115,98],grass:[82,105,66],tactile:[183,148,63]}[kind],r=randFactory(seedFor(kind)),{canvas,c}=surface(size,base,r,kind==='asphalt'?27:kind==='grass'?38:17);
 if(kind==='asphalt'){
   for(let i=0;i<8000;i++){const x=r()*512,y=r()*512,a=r()*.9+.35;c.fillStyle=i%4?'rgba(205,205,190,.13)':'rgba(12,13,13,.28)';c.fillRect(x,y,a,a*.7);}
 }else if(kind==='sidewalk'||kind==='concrete'||kind==='roof'){
   const step=kind==='roof'?256:128;
   for(let y=0;y<512;y+=step)for(let x=0;x<512;x+=step){
     const a=r()*.07;c.fillStyle='rgba(40,38,33,'+a+')';c.fillRect(x,y,step,step);
     line(c,x,y,x+step,y,'rgba(56,53,47,.23)',2);line(c,x,y,x,y+step,'rgba(56,53,47,.23)',2);
     line(c,x+1,y+1,x+step-1,y+1,'rgba(255,255,255,.12)',1);
   }
 }else if(kind==='grass'){
   for(let i=0;i<2500;i++){const x=r()*512,y=r()*512;c.fillStyle=i%3?'rgba(44,79,34,.21)':'rgba(157,157,72,.19)';c.fillRect(x,y,1+r()*2,1+r()*4);}
 }
 return canvas;
}
function getCanvas(kind,size,isFacade){const key=kind+'_'+size;if(!canvases.has(key))canvases.set(key,isFacade?facadeCanvas(kind,size):roadCanvas(kind,size));return canvases.get(key)}
function replaceMap(m,canvas){
 const prior=m.map,tex=new THREE.CanvasTexture(canvas);
 tex.colorSpace=THREE.SRGBColorSpace;tex.wrapS=tex.wrapT=THREE.RepeatWrapping;
 tex.magFilter=THREE.LinearFilter;tex.minFilter=THREE.LinearMipmapLinearFilter;tex.generateMipmaps=true;
 tex.anisotropy=Math.min(prior?.anisotropy||4,8);tex.flipY=true;
 if(prior){tex.repeat.copy(prior.repeat);tex.offset.copy(prior.offset);tex.rotation=prior.rotation;tex.center.copy(prior.center);prior.dispose()}
 m.map=tex;
}
export function upgradeSurface(m){
 const name=(m.name||'').toLowerCase(),key=name.replace(/_far$/,'');
 if(m.userData.henanArchitecture)return;
 const d=getDesign(name);
 if(d&&m.map){
   m.userData.henanArchitecture=true;
   replaceMap(m,getCanvas(key,name.endsWith('_far')?256:512,true));
   m.color.setRGB(1,1,1);m.roughness=d.glass?.4:.9;m.metalness=d.glass?.14:.015;
   m.envMapIntensity=d.glass?.95:.3;
   // The original normal/ORM textures encode a different window layout.
   // Removing them avoids old window shapes and roughness showing through the new tiles.
   for(const p of ['normalMap','metalnessMap','roughnessMap','aoMap']){m[p]?.dispose();m[p]=null}
   const [x0,y0,x1,y1]=d.wins;
   m.onBeforeCompile=s=>{
    s.vertexShader=s.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vBuildingPosition;')
      .replace('#include <project_vertex>','#include <project_vertex>\nvBuildingPosition=(modelMatrix*vec4(transformed,1.0)).xyz;');
    s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vBuildingPosition;\nfloat blockHash(vec2 q){return fract(sin(dot(q,vec2(123.17,273.89)))*43758.5453);}')
      .replace('#include <color_fragment>',`#include <color_fragment>
      vec2 uvCell=fract(vMapUv);
      float winMask=step(${x0.toFixed(5)},uvCell.x)*step(uvCell.x,${x1.toFixed(5)})*step(${(1-y1).toFixed(5)},uvCell.y)*step(uvCell.y,${(1-y0).toFixed(5)});
      float sheet=blockHash(floor(vMapUv)+floor(vBuildingPosition.xz/41.0)*11.0);
      float wash=blockHash(floor(vBuildingPosition.xz/43.0));
      diffuseColor.rgb*=mix(0.96,1.035,wash)*mix(1.0,mix(0.81,1.10,sheet),winMask);
      `)
      .replace('#include <roughnessmap_fragment>','#include <roughnessmap_fragment>\nroughnessFactor=mix(roughnessFactor,0.27,winMask);')
      .replace('#include <metalnessmap_fragment>','#include <metalnessmap_fragment>\nmetalnessFactor=mix(metalnessFactor,0.13,winMask);');
   };
   m.customProgramCacheKey=()=> 'henan-fa-'+key;
   m.needsUpdate=true;
 }else if(m.map&&['asphalt','roof','sidewalk','concrete','ground','grass'].includes(key)){
   m.userData.henanArchitecture=true;replaceMap(m,getCanvas(key,name.endsWith('_far')?128:256,false));
   m.color.setRGB(1,1,1);m.roughness=key==='asphalt'?.96:.92;m.metalness=.0;m.envMapIntensity=.1;
   if(m.normalScale)m.normalScale.multiplyScalar(key==='asphalt'?.5:.65);
   m.needsUpdate=true;
 }
}
