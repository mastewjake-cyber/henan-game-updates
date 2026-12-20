import * as THREE from 'three';
// Recover existing tree positions from trunk mesh connected components, not new random locations.
export function upgradeTrees(group,lod){
 if(lod>1)return 0;
 const trunks=[],old=[];
 group.updateMatrixWorld(true);
 const inv=group.matrixWorld.clone().invert();
 group.traverse(o=>{if(!o.isMesh||Array.isArray(o.material))return;const n=o.material.name;if(n==='trunk')trunks.push(o);if(/^foliage2?$/.test(n))old.push(o)});
 if(!trunks.length||!old.length)return 0;
 const trees=[];
 for(const o of trunks){const p=o.geometry.attributes.position,idx=o.geometry.index, parent=Int32Array.from({length:p.count},(_,i)=>i),seen=new Map();
 const root=i=>{while(parent[i]!==i){parent[i]=parent[parent[i]];i=parent[i]}return i};const join=(a,b)=>{parent[root(a)]=root(b)};
 for(let i=0;i<p.count;i++){const k=[p.getX(i),p.getY(i),p.getZ(i)].map(v=>Math.round(v*1000)).join(',');if(seen.has(k))join(i,seen.get(k));else seen.set(k,i)}
 for(let i=0;i+2<(idx?idx.count:p.count);i+=3){const a=idx?idx.getX(i):i;join(a,idx?idx.getX(i+1):i+1);join(a,idx?idx.getX(i+2):i+2)}
 const boxes=new Map(),v=new THREE.Vector3(),mat=inv.clone().multiply(o.matrixWorld);
 for(let i=0;i<p.count;i++){const k=root(i);if(!boxes.has(k))boxes.set(k,new THREE.Box3());boxes.get(k).expandByPoint(v.fromBufferAttribute(p,i).applyMatrix4(mat))}
 for(const b of boxes.values()){const s=b.getSize(new THREE.Vector3()),c=b.getCenter(new THREE.Vector3());if(s.y>1.3&&s.y<8&&s.x<1.3&&s.z<1.3)trees.push({x:c.x,z:c.z,y:b.min.y,h:s.y,r:Math.max(.09,s.x/2,s.z/2)})}
 }
 if(!trees.length||trees.length>400)return 0;
 const count=lod===0?9:5;
 const leaf=new THREE.InstancedMesh(new THREE.IcosahedronGeometry(1,lod===0?2:1),new THREE.MeshStandardMaterial({roughness:.94,metalness:0,envMapIntensity:.12}),trees.length*count);
 const branch=new THREE.InstancedMesh(new THREE.CylinderGeometry(.055,.105,1,7),new THREE.MeshStandardMaterial({color:0x68523b,roughness:1}),trees.length*3);
 const dummy=new THREE.Object3D(),color=new THREE.Color(),up=new THREE.Vector3(0,1,0);let k=0,b=0;
 for(const t of trees){let seed=(Math.round(t.x*113+t.z*337)>>>0)||1;const rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296};const r=1.35+rand()*.65;
 for(let j=0;j<count;j++){const a=j*2.39996+rand()*.4,d=j===0?0:r*(.48+rand()*.38);dummy.position.set(t.x+Math.cos(a)*d,t.y+t.h+1.0+(j===0?1.1:rand()*1.25),t.z+Math.sin(a)*d);dummy.rotation.set(rand()*.7,a,rand()*.5);dummy.scale.set(r*(.8+rand()*.3),r*(.8+rand()*.45),r*(.8+rand()*.3));dummy.updateMatrix();leaf.setMatrixAt(k,dummy.matrix);color.setHSL(.23+rand()*.075,.28+rand()*.22,.25+rand()*.13);leaf.setColorAt(k++,color)}
 for(let j=0;j<3;j++){const a=j*2.094+rand(),start=new THREE.Vector3(t.x,t.y+t.h*.68,t.z),end=new THREE.Vector3(t.x+Math.cos(a)*r*.85,t.y+t.h+1.1,t.z+Math.sin(a)*r*.85),d=end.clone().sub(start);dummy.position.copy(start).addScaledVector(d,.5);dummy.quaternion.setFromUnitVectors(up,d.clone().normalize());dummy.scale.set(1,d.length(),1);dummy.updateMatrix();branch.setMatrixAt(b++,dummy.matrix)}
 }
 for(const o of old)o.visible=false;
 for(const m of [leaf,branch]){m.instanceMatrix.needsUpdate=true;m.computeBoundingSphere();m.receiveShadow=true;m.castShadow=lod===0;group.add(m)}
 return trees.length;
}
