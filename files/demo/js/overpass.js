import * as T from 'three';
// Corrections in local metres. Keep the original deck and guardrail triangles.
const corrections={
 '485_10':[0,.95,.56], '487_1':[0,-2.5], '489_2':[-1,0],
 '490_4':[0,-2.4], '491_5':[4.3,0], '491_16':[2,3.3],
 '492_2':[-2,1.3], '544_1':[0,-2.3]
};
export function alignSupports(scene,objects){
 const moved=[];
 for(const o of objects){
  const delta=corrections[o.id.replace(/^pier_724847/,'')];
  if(o.type!=='pier'||!delta)continue;
  const [dx,dz,s=1]=delta,{min,max}=o.bbox_m;
  const x=(min[0]+max[0])/2,z=(min[2]+max[2])/2,h=max[1];
  const edits=[];
  scene.traverse(m=>{
   if(!m.isMesh||!['concrete','frame_metal','marking_yellow'].includes(m.material.name))return;
   const p=m.geometry.attributes.position,idx=m.geometry.index;
   const ids=new Set();
   for(let i=0;i<p.count;i++){
    const u=Math.abs(p.getX(i)-x),v=Math.abs(p.getZ(i)-z),y=p.getY(i);
    if(u>1.37||v>1.37||y<0||y>h)continue;
    if(m.material.name==='concrete'&&![.9,1.3].some(r=>Math.abs(u-r)<.065&&Math.abs(v-r)<.065))continue;
    if(m.material.name==='marking_yellow'&&(Math.abs(u-.96)>.065||Math.abs(v-.96)>.065))continue;
    if(m.material.name==='frame_metal'&&(v>.16||u<.85))continue;
    ids.add(i);
   }
   if(!ids.size)return;
   // Never stretch an unrelated triangle across the carriageway.
   if(idx)for(let i=0;i<idx.count;i+=3){
    const n=Number(ids.has(idx.getX(i)))+Number(ids.has(idx.getX(i+1)))+Number(ids.has(idx.getX(i+2)));
    if(n&&n!==3)return;
   }
   edits.push({m,p,ids});
  });
  if(!edits.some(e=>e.m.material.name==='concrete'&&e.ids.size>=40))continue;
  for(const {m,p,ids} of edits){
   for(const i of ids)p.setXYZ(i,x+dx+(p.getX(i)-x)*s,p.getY(i),z+dz+(p.getZ(i)-z)*s);
   p.needsUpdate=true;m.geometry.computeBoundingBox();m.geometry.computeBoundingSphere();
  }
  for(const [a,k] of [[min,-1],[max,1]]){a[0]=x+dx+k*1.3*s;a[2]=z+dz+k*1.3*s}
  moved.push([o.id,edits.map(e=>e.ids.size)]);
  if(Math.hypot(dx,dz)>1.7){
   const cap=new T.Mesh(new T.BoxGeometry(Math.hypot(dx,dz)+1.95,.55,1.95),new T.MeshStandardMaterial({color:0xaba69b,roughness:.95}));
   cap.position.set(x+dx/2,h-.68,z+dz/2);cap.rotation.y=-Math.atan2(dz,dx);cap.receiveShadow=true;scene.add(cap);
  }
 }
 return moved;
}
