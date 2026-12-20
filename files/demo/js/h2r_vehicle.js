import * as THREE from 'three';
import {H2R_GLTF} from './h2r_asset.js';

export function decodeH2R(){
 const raw=atob(H2R_GLTF),bytes=new Uint8Array(raw.length);
 for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i);
 return bytes.buffer;
}
export function attachH2R(model,vehicle){
 model.updateMatrixWorld(true);
 const wheelParts=[];
 for(const node of [...model.children]){
   const label=node.name||'';
   if(!/^(前轮|后轮)/.test(label))continue;
   const box=new THREE.Box3().setFromObject(node),pivot=new THREE.Group();
   box.getCenter(pivot.position);
   model.add(pivot);model.updateMatrixWorld(true);pivot.attach(node);
   wheelParts.push({pivot,radius:(box.max.y-box.min.y)/2,front:label.startsWith('前轮')});
 }
 if(wheelParts.length!==2)throw new Error('H2R wheel assembly incomplete');
 const box=new THREE.Box3().setFromObject(model);
 if(![box.min.x,box.min.y,box.min.z,box.max.x,box.max.y,box.max.z].every(Number.isFinite))throw Error('H2R invalid bounds');
 const old=[...vehicle.children],geos=new Set(),mats=new Set();
 for(const child of old){child.traverse(o=>{if(o.isMesh){geos.add(o.geometry);for(const m of [].concat(o.material))mats.add(m)}});vehicle.remove(child)}
 for(const g of geos)g.dispose();for(const m of mats)m.dispose();
 const mount=new THREE.Group();mount.name='Kawasaki_Ninja_H2R';
 // Original asset faces +X with Y up; vehicle physics uses +Z forward.
 mount.rotation.y=-Math.PI/2;
 model.position.set(-(box.min.x+box.max.x)/2,-box.min.y,-(box.min.z+box.max.z)/2);
 mount.position.y=-.74;
 model.traverse(o=>{if(o.isMesh){o.castShadow=false;o.receiveShadow=true;for(const m of [].concat(o.material)){
   if(m.isMeshStandardMaterial){m.envMapIntensity=1.0;if(m.transparent){m.depthWrite=false;m.side=THREE.DoubleSide}}
 }}});
 // One modest shadow proxy is cheaper on Android than submitting all 64 visible parts.
 const proxy=new THREE.Mesh(new THREE.BoxGeometry(1.56,.67,.61),new THREE.MeshBasicMaterial({colorWrite:false,depthWrite:false}));
 proxy.position.set(0,.35,0);proxy.castShadow=true;proxy.visible=true;mount.add(proxy);
 mount.add(model);vehicle.add(mount);
 const yawMount=new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,1,0),-Math.PI/2),leanAxis=new THREE.Vector3(0,0,1);
 let lean=0;
 return {mount,model,wheelParts,box,update(dt,speed,steer=0){
   for(const {pivot,radius} of wheelParts){pivot.rotation.z-=dt*speed/Math.max(radius,.1);if(Math.abs(pivot.rotation.z)>Math.PI*200)pivot.rotation.z%=Math.PI*2;}
   // Visual bank only. Keep the previously stable collision model and camera.
   const target=-Math.max(-.36,Math.min(.36,steer*Math.min(Math.abs(speed)/7,1)*.92));
   lean+=(target-lean)*(-Math.expm1(-dt*9));
   mount.quaternion.setFromAxisAngle(leanAxis,lean).multiply(yawMount);
 }};
}
export async function installH2R(loader,vehicle){
 const gltf=await loader.parseAsync(decodeH2R(),'');
 const bike=attachH2R(gltf.scene,vehicle);return bike;
}
