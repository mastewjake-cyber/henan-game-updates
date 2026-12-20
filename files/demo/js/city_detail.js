import * as THREE from 'three';
// Original procedural detail. No external assets or changes to collision.
// The supplied GLBs contain inward-facing exterior wall triangles at multiple LODs.
// Opaque double-sided shells keep the exterior visible without changing mesh or collision data.
export function sealBuildingMaterial(m) {
  const name=(m.name||'').toLowerCase();
  if(!/^(facade_|glass_curtain|roof(?:_|$)|shop_|awning(?:_|$)|frame_metal(?:_|$)|glass_panel(?:_|$))/.test(name))return;
  m.side=THREE.DoubleSide;
  m.transparent=false;
  m.opacity=1;
  m.alphaTest=0;
  m.depthTest=true;
  m.depthWrite=true;
  if('transmission' in m)m.transmission=0;
  if(/^glass_panel/.test(name)){
    // No furnished interior exists yet: use opaque tinted reflective glazing.
    m.color.setHex(0x526c78);
    m.roughness=.24;
    m.metalness=.12;
  }
  m.needsUpdate=true;
}

export function refineFacade(m) {
  sealBuildingMaterial(m);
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

// The exported quads may face inward. Locate the solid side under the roof.
function walls(group){
  const roofs=[], edges=[]
  group.traverse(o=>{
    if(!o.isMesh)return
    const name=o.material.name,g=o.geometry,p=g.attributes.position
    if(name==='roof'){
      const ix=g.index
      for(let j=0;j<ix.count;j+=3){
        const a=ix.getX(j),b=ix.getX(j+1),c=ix.getX(j+2)
        roofs.push([p.getX(a),p.getZ(a),p.getX(b),p.getZ(b),p.getX(c),p.getZ(c)])
      }
    }
    if(!/^(facade_|glass_curtain|shop_band$)/.test(name))return
    for(let i=0;i+3<p.count;i+=4){
      const dx=p.getX(i+1)-p.getX(i),dz=p.getZ(i+1)-p.getZ(i),w=Math.hypot(dx,dz)
      if(w<5)continue
      edges.push({name,w,x:p.getX(i)+dx/2,z:p.getZ(i)+dz/2,nx:-dz/w,nz:dx/w,base:p.getY(i),h:p.getY(i+2)})
    }
  })
  function inside(x,z){
    for(const [a,b,c,d,e,f] of roofs){
      if(x<Math.min(a,c,e)||x>Math.max(a,c,e)||z<Math.min(b,d,f)||z>Math.max(b,d,f))continue
      const u=(c-a)*(z-b)-(d-b)*(x-a),v=(e-c)*(z-d)-(f-d)*(x-c),r=(a-e)*(z-f)-(b-f)*(x-e)
      if(Math.min(u,v,r)>=0||Math.max(u,v,r)<=0)return true
    }
    return false
  }
  return edges.filter(e=>{
    const {x,z,nx,nz}=e
    const front=inside(x+nx*.65,z+nz*.65),back=inside(x-nx*.65,z-nz*.65)
    if(front===back)return false
    if(front){e.nx=-nx;e.nz=-nz}
    return true
  })
}

export function streetFronts(group,lod){
  if(lod!==0)return
  const limit=4600,mat=new THREE.MeshLambertMaterial(),blocks=new THREE.InstancedMesh(new THREE.BoxGeometry(),mat,limit)
  const matrix=new THREE.Matrix4(),color=new THREE.Color(),letters=[],uv=[]
  const stores=['北岗胡辣汤','邻里便利','文化路烩面','老周车行','拐角水煎包','新鲜果铺','笔墨文具','邻里驿站']
  const paints=['#9c3829','#167267','#234965','#344153','#ad5227','#487243','#375885','#925336']
  let count=0
  const edges=walls(group)
  // Reserve the first pass for shopfronts and the lower storeys.
  for(let level=-1;level<5;level++)for(const e of edges){
    const {name,x,z,nx,nz,w,h,base}=e,shop=name==='shop_band'
    if(shop!==(level===-1)||count>limit-24)continue
    const seed=Math.abs(Math.round(x*13+z*37))
    function box(u,y,d,a,b,c,tint){
      matrix.set(nz*a,0,nx*c,x+nz*u+nx*d, 0,b,0,y, -nx*a,0,nz*c,z-nx*u+nz*d, 0,0,0,1)
      blocks.setMatrixAt(count,matrix)
      blocks.setColorAt(count++,color.set(tint))
    }
    const trim=seed%2?0xd4c9b8:0xbabec0,steel=0x34434a
    if(shop){
      const bays=Math.max(1,Math.round(w/6.7)),s=(w-.18)/bays
      for(let j=0;j<bays&&count<=limit-24;j++){
        const u=(j+.5-bays/2)*s,k=(seed+j*3)%8
        box(u,1.53,.08,s-.06,3.04,.18,steel)
        for(const side of [-1,1]){
          box(u+side*(s/2-.11),1.6,.18,.19,3.2,.36,trim)
          box(u+side*(s/4+.37),1.55,.19,s/2-1.22,2.13,.07,k%2?0x53727b:0x40525b)
          box(u+side*.44,1.31,.2,.79,2.5,.1,0x263e48)
          box(u+side*.12,1.21,.31,.05,.56,.11,0xdfc79c)
          box(u+side*(s/4+.37),.42,.25,s/2-1.19,.13,.24,trim)
          box(u+side*(s/4+.37),2.21,.24,s/2-1.21,.05,.05,steel)
        }
        box(u,2.73,.46,s-.08,.13,1.02,paints[k])
        box(u,2.65,.96,s-.08,.09,.06,0xf5dfb1)
        box(u,3.74,.19,s-.05,.89,.39,steel)
        const a=s/2-.09
        for(const [t,y] of [[-a,3.34],[a,3.34],[a,4.14],[-a,3.34],[a,4.14],[-a,4.14]]){
          letters.push(x+nz*(u+t)+nx*.41,y,z-nx*(u+t)+nz*.41)
          uv.push(t<0?.005:.995,1-(k+(y<4?.98:.02))/8)
        }
      }
      continue
    }
    const y=base+1.55+level*3
    if(y+1.1>=h)continue
    const home=/residential|low/.test(name)
    if(!level){
      box(0,base+.24,.08,w,.42,.19,0x736e65)
      box(0,base+2.86,.11,w,.16,.28,trim)
      if(!base&&home&&w>9){
        box(0,1.23,.1,2.45,2.46,.24,steel)
        for(const i of [-1,1]){
          box(i*.51,1.28,.25,.93,2.15,.09,0x455960)
          box(i*1.32,1.29,.22,.21,2.58,.48,trim)
        }
        box(0,2.6,.64,3.3,.19,1.35,trim)
      }
    }
    const n=Math.max(1,Math.floor(w/5)),step=w/n
    for(let i=0;i<n&&count<=limit-18;i++){
      const u=(i+.5-n/2)*step
      if(n>2&&(i+seed)%2===0)continue
      if(!level&&!base&&home&&w>9&&Math.abs(u)<3)continue
      const balcony=home&&level>0&&(seed+i)%3===0
      const width=Math.min(step*.68,home?2.45:3.85)
      box(u,y,.064,width,1.62,.15,steel)
      for(const sign of [-1,1])box(u+sign*width*.24,y,.15,width*.445,1.43,.05,
        (seed+level*7+i)%9===0?0xb39772:((seed+i+level)%3?0x455e6c:0x71858c))
      box(u,y-.86,.14,width+.22,.13,.34,trim)
      if(balcony){
        box(u,y-1.13,.48,3.15,.19,1.04,trim)
        box(u,y-.58,.95,3,.75,.08,0x627880)
        box(u,y-.14,.95,3.1,.07,.11,steel)
        for(const f of [-1,1]){
          box(u+f*1.47,y-.6,.51,.1,.94,.98,trim)
          box(u+f*.51,y-.6,.96,.048,.94,.11,steel)
        }
      }else if(home&&level>0&&(seed+i+level)%4===1&&step>5.3){
        box(u+1.88,y-.52,.25,.91,.61,.52,0xcacac2)
        for(let l=0;l<4;l++)box(u+1.8,y-.68+l*.11,.52,.56,.045,.035,0x606666)
      }else if(!home)box(u,y+.87,.24,width+.32,.1,.55,trim)
    }
  }
  blocks.count=count
  if(count){blocks.computeBoundingSphere();group.add(blocks)}
  else{blocks.geometry.dispose();mat.dispose();blocks.dispose()}
  if(!letters.length)return
  const canvas=document.createElement('canvas')
  canvas.width=512;canvas.height=768
  const ctx=canvas.getContext('2d')
  ctx.textAlign='center';ctx.textBaseline='middle';ctx.font='bold 59px sans-serif'
  stores.forEach((s,i)=>{
    ctx.fillStyle=paints[i];ctx.fillRect(0,i*96,512,96)
    ctx.fillStyle='#fff1cd';ctx.fillText([...s].join(' '),256,i*96+49,470)
  })
  const map=new THREE.CanvasTexture(canvas)
  map.colorSpace=THREE.SRGBColorSpace
  const geo=new THREE.BufferGeometry()
  geo.setAttribute('position',new THREE.Float32BufferAttribute(letters,3))
  geo.setAttribute('uv',new THREE.Float32BufferAttribute(uv,2))
  group.add(new THREE.Mesh(geo,new THREE.MeshBasicMaterial({map,side:THREE.DoubleSide})))
}
