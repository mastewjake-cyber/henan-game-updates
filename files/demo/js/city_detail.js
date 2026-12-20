import * as THREE from 'three';
// Original procedural detail. No external assets or changes to collision.
export function refineFacade(m) {
  const name=(m.name||'').toLowerCase();
  if (!/^facade_|^glass_curtain$/.test(name) || m.userData.cityDetail) return;
  m.userData.cityDetail=true;
  const glass=name==='glass_curtain';
  m.envMapIntensity=glass?0.85:0.22;
  if(!glass) m.metalness=0.12;
  m.onBeforeCompile=s=>{
    s.vertexShader=s.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vCityPos;')
      .replace('#include <project_vertex>','#include <project_vertex>\nvCityPos=(modelMatrix*vec4(transformed,1.0)).xyz;');
    s.fragmentShader=s.fragmentShader.replace('#include <common>',`#include <common>
      varying vec3 vCityPos;
      float cityHash(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453);}`)
      .replace('#include <color_fragment>',`#include <color_fragment>
      vec3 p=vCityPos;
      float nearDetail=1.0-smoothstep(55.0,155.0,length(vViewPosition));
      float variation=cityHash(floor(p.xz/19.0));
      diffuseColor.rgb*=mix(vec3(0.91,0.94,0.98),vec3(1.05,1.01,0.94),variation);
      ${glass?`float pane=cityHash(floor(vec2(p.x+p.z,p.y)/3.2));
      diffuseColor.rgb*=mix(1.0,mix(0.82,1.13,pane),nearDetail);`:`float floorLine=1.0-smoothstep(0.025,0.12,abs(fract(p.y/3.0)-0.5));
      float plinth=1.0-smoothstep(0.45,0.65,p.y);
      diffuseColor.rgb*=1.0-nearDetail*(0.075*floorLine+0.22*plinth);`}
      `);
  };
  m.customProgramCacheKey=()=>glass?'city013-glass':'city013-wall';
  m.needsUpdate=true;
}
// Add small rooftop mechanical housings only inside large horizontal roof triangles.
// Incenter clearance guarantees the box footprint stays inside its source triangle.
export function roofDetails(group,lod){
  if(lod>1)return 0;
  group.updateMatrixWorld(true);
  const candidates=[],a=new THREE.Vector3(),b=new THREE.Vector3(),c=new THREE.Vector3(),u=new THREE.Vector3(),v=new THREE.Vector3();
  group.traverse(o=>{
    if(!o.isMesh||!o.visible||!/^roof$/.test(o.material?.name||''))return;
    const g=o.geometry,p=g.attributes.position,idx=g.index;
    if(!p)return;
    for(let i=0;i+2<(idx?idx.count:p.count);i+=3){
      a.fromBufferAttribute(p,idx?idx.getX(i):i).applyMatrix4(o.matrixWorld);
      b.fromBufferAttribute(p,idx?idx.getX(i+1):i+1).applyMatrix4(o.matrixWorld);
      c.fromBufferAttribute(p,idx?idx.getX(i+2):i+2).applyMatrix4(o.matrixWorld);
      if(a.y<5||Math.max(Math.abs(a.y-b.y),Math.abs(a.y-c.y))>0.04)continue;
      const A=b.distanceTo(c),B=a.distanceTo(c),C=a.distanceTo(b),sum=A+B+C;
      const r=u.subVectors(b,a).cross(v.subVectors(c,a)).length()/sum;
      if(!(r>1.5))continue;
      const pos=a.clone().multiplyScalar(A).addScaledVector(b,B).addScaledVector(c,C).multiplyScalar(1/sum);
      if(candidates.some(q=>q.distanceToSquared(pos)<36))continue;
      candidates.push(pos);if(candidates.length>=48)break;
    }
  });
  if(!candidates.length)return 0;
  const root=new THREE.Group();root.name='city013_roof_details';
  const mat=new THREE.MeshStandardMaterial({color:0x858d90,roughness:.83,metalness:.15});
  const mesh=new THREE.InstancedMesh(new THREE.BoxGeometry(1.5,.75,1.1),mat,candidates.length);
  const matrix=new THREE.Matrix4();candidates.forEach((p,i)=>{p.y+=.375;group.worldToLocal(p);matrix.makeTranslation(p.x,p.y,p.z);mesh.setMatrixAt(i,matrix);});
  mesh.instanceMatrix.needsUpdate=true;mesh.computeBoundingSphere();mesh.receiveShadow=true;root.add(mesh);group.add(root);return candidates.length;
}
